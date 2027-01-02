#pragma once

#include "vg/vg_asset_importer.hpp"
#include "vg/vg_types.hpp"

#include <glm/glm.hpp>
#include <imgui.h>
#include <raylib.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

namespace vg {

struct VG_EditorAssetEntry {
    std::string m_rel_path;
    std::string m_filename;
    std::string m_ext;
    bool m_is_imported = false;
    bool m_is_clysm_companion = false;
    bool m_is_prefab = false;
};

struct VG_AssetsPanelState {
    std::vector<VG_EditorAssetEntry> m_entries;
    VG_AssetImportOptions m_import_opts{};
    bool m_auto_on_drop = false;
    bool m_auto_spawn = false;
    bool m_show_importer_window = false;
    char m_manual_import_path_buf[512] = "";
    std::vector<std::string> m_pending_import_files;
    VG_AssetImportResult m_pending_import_probe{};
    std::string m_last_imported_path;
    std::string m_status_msg;
    bool m_status_ok = true;
};

struct VG_AssetsPanelCallbacks {
    std::function<void()> m_save_scene_json;
    std::function<void()> m_load_scene_json;
    std::function<void(const std::string& rel_path)> m_load_scene_file;
    std::function<void(const std::string& rel_path, const std::string& filename, const std::string& ext)> m_spawn_asset;
    std::function<void(const std::string& rel_path, const std::string& filename)> m_spawn_flexbody;
    std::function<void(const std::string& rel_path)> m_load_rig;
    std::function<void(const std::string& rel_path)> m_load_level;
    std::function<void(const std::string& rel_path)> m_spawn_skeleton;
    std::function<void(const std::string& rel_path)> m_spawn_prefab;
};

inline void vg_refreshAssetBrowserList(VG_AssetsPanelState& state) {
    namespace fs = std::filesystem;
    state.m_entries.clear();
    std::error_code ec;
    fs::create_directories("assets/imported", ec);
    fs::create_directories("assets/prefabs", ec);

    auto scanFolder = [&](const fs::path& dir_p, bool is_imported_dir, bool is_prefab_dir = false) {
        if (!fs::exists(dir_p, ec) || !fs::is_directory(dir_p, ec)) return;
        std::vector<fs::path> found;
        for (const auto& entry : fs::directory_iterator(dir_p, ec)) {
            if (entry.is_regular_file(ec)) {
                found.push_back(entry.path());
            }
        }
        std::sort(found.begin(), found.end(), [](const fs::path& a, const fs::path& b) {
            return a.filename().string() < b.filename().string();
        });
        for (const fs::path& p : found) {
            const std::string ext = vg_lowercaseAssetExt(p.string());
            if (is_prefab_dir) {
                if (ext != ".vgprefab") continue;
            } else if (ext != ".glb" && ext != ".gltf" && ext != ".obj" && ext != ".vgskel" && ext != ".json" && ext != ".vgscene") {
                continue;
            }
            VG_EditorAssetEntry item{};
            item.m_rel_path = p.generic_string();
            item.m_filename = p.filename().string();
            item.m_ext = ext;
            item.m_is_imported = is_imported_dir;
            item.m_is_prefab = is_prefab_dir;
            if (ext == ".json") {
                fs::path sib_glb = p;
                sib_glb.replace_extension(".glb");
                fs::path sib_gltf = p;
                sib_gltf.replace_extension(".gltf");
                item.m_is_clysm_companion = fs::exists(sib_glb, ec) || fs::exists(sib_gltf, ec);
            }
            state.m_entries.push_back(std::move(item));
        }
    };

    scanFolder("assets/prefabs", false, true);
    scanFolder("assets/imported", true);
    scanFolder("assets", false);
}

inline void vg_runAssetsBatchImport(
    VG_AssetsPanelState& state,
    const std::vector<std::string>& files_to_import,
    const VG_AssetsPanelCallbacks& cb
) {
    if (files_to_import.empty()) return;
    VG_Size ok_count = 0;
    VG_AssetImportResult last_res{};
    std::string first_err;
    for (const std::string& src_file : files_to_import) {
        VG_AssetImportResult res{};
        if (vg_importAssetFile(src_file, state.m_import_opts, res)) {
            ++ok_count;
            last_res = res;
        } else if (first_err.empty()) {
            first_err = res.m_error_msg;
        }
    }
    vg_refreshAssetBrowserList(state);
    if (ok_count > 0) {
        state.m_last_imported_path = last_res.m_imported_path;
        state.m_status_ok = (ok_count == files_to_import.size());
        if (files_to_import.size() == 1) {
            state.m_status_msg = "Importado: " + last_res.m_imported_path +
                " (" + std::to_string(last_res.m_vertex_count) + " verts, " +
                std::to_string(last_res.m_triangle_count) + " tris" +
                (last_res.m_bone_count > 0 ? (", " + std::to_string(last_res.m_bone_count) + " bones") : "") + ")";
        } else {
            state.m_status_msg = "Importados " + std::to_string(ok_count) + "/" +
                std::to_string(files_to_import.size()) + " assets en assets/imported/ (ultimo: " +
                last_res.m_imported_path + ")";
        }
        if (state.m_auto_spawn && cb.m_spawn_asset) {
            const std::filesystem::path imp_p(last_res.m_imported_path);
            cb.m_spawn_asset(
                last_res.m_imported_path,
                imp_p.filename().string(),
                vg_lowercaseAssetExt(last_res.m_imported_path)
            );
        }
    } else {
        state.m_status_ok = false;
        state.m_status_msg = "Error al importar: " + (first_err.empty() ? "fallo desconocido." : first_err);
    }
}

inline void vg_handleAssetsDragDrop(VG_AssetsPanelState& state, const VG_AssetsPanelCallbacks& cb) {
    if (!IsFileDropped()) {
        return;
    }

    FilePathList dropped = LoadDroppedFiles();
    std::vector<std::string> valid_drops;
    int32_t skipped_ext = 0;
    for (uint32_t di = 0; di < dropped.count; ++di) {
        if (dropped.paths[di] == nullptr) continue;
        const std::string p_str(dropped.paths[di]);
        if (vg_isSupportedImportAssetExt(p_str)) {
            valid_drops.push_back(p_str);
        } else {
            ++skipped_ext;
        }
    }
    UnloadDroppedFiles(dropped);

    if (!valid_drops.empty()) {
        if (state.m_auto_on_drop) {
            vg_runAssetsBatchImport(state, valid_drops, cb);
        } else {
            state.m_pending_import_files = std::move(valid_drops);
            vg_probeImportAsset(state.m_pending_import_files.front(), state.m_pending_import_probe);
            std::snprintf(
                state.m_manual_import_path_buf,
                sizeof(state.m_manual_import_path_buf),
                "%s",
                state.m_pending_import_files.front().c_str()
            );
            state.m_show_importer_window = true;
        }
    } else if (skipped_ext > 0) {
        state.m_status_ok = false;
        state.m_status_msg = "Drag & Drop ignorado: solo se admiten archivos .glb, .gltf y .obj.";
    }
}

inline void vg_drawAssetsPanel(VG_AssetsPanelState& state, const VG_AssetsPanelCallbacks& cb) {
    if (ImGui::Begin("Assets")) {
        if (ImGui::Button("Save assets/scene.json")) {
            if (cb.m_save_scene_json) {
                cb.m_save_scene_json();
            }
            vg_refreshAssetBrowserList(state);
        }
        ImGui::SameLine();
        if (ImGui::Button("Load assets/scene.json")) {
            if (cb.m_load_scene_json) {
                cb.m_load_scene_json();
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Import Asset...")) {
            state.m_show_importer_window = true;
        }
        ImGui::SameLine();
        if (ImGui::Button("Refresh")) {
            vg_refreshAssetBrowserList(state);
        }
        ImGui::SameLine();
        ImGui::Checkbox("Auto-Drop", &state.m_auto_on_drop);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Si esta activo, soltar .glb/.gltf/.obj en la ventana importa directo a assets/imported/ con la escala/orientacion actual. Si no, abre el dialogo de ajustes.");
        }
        ImGui::SameLine();
        ImGui::TextDisabled("| Drag & Drop .glb / .gltf / .obj -> assets/imported/");

        if (!state.m_status_msg.empty()) {
            const ImVec4 col = state.m_status_ok
                ? ImVec4(0.45f, 0.95f, 0.55f, 1.0f)
                : ImVec4(0.98f, 0.45f, 0.40f, 1.0f);
            ImGui::TextColored(col, "%s", state.m_status_msg.c_str());
        }
        ImGui::Separator();

        auto renderAssetRow = [&](const VG_EditorAssetEntry& item) {
            const std::string& ext = item.m_ext;
            const std::string& rel = item.m_rel_path;
            const std::string& fname = item.m_filename;

            ImGui::PushID(rel.c_str());
            if (item.m_is_prefab) {
                ImGui::Text("[PREFAB] %s", fname.c_str());
                ImGui::SameLine();
                if (ImGui::SmallButton("Spawn") && cb.m_spawn_prefab) {
                    cb.m_spawn_prefab(rel);
                }
            } else if (ext == ".obj" || ext == ".glb" || ext == ".gltf") {
                const char* badge = (ext == ".glb") ? "[GLB]" : ((ext == ".gltf") ? "[GLTF]" : "[OBJ]");
                if (!state.m_last_imported_path.empty() && rel == state.m_last_imported_path) {
                    ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.60f, 1.0f), "[NEW] %s %s", badge, fname.c_str());
                } else {
                    ImGui::Text("%s %s", badge, fname.c_str());
                }
                ImGui::SameLine();
                if (ImGui::SmallButton("Spawn") && cb.m_spawn_asset) {
                    cb.m_spawn_asset(rel, fname, ext);
                }
                ImGui::SameLine();
                if (ImGui::SmallButton("Flexbody") && cb.m_spawn_flexbody) {
                    cb.m_spawn_flexbody(rel, fname);
                }
                if (ext == ".glb" || ext == ".gltf") {
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Rig") && cb.m_load_rig) {
                        cb.m_load_rig(rel);
                    }
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Level") && cb.m_load_level) {
                        cb.m_load_level(rel);
                    }
                }
            } else if (ext == ".vgskel") {
                ImGui::Text("[SKEL] %s", fname.c_str());
                ImGui::SameLine();
                if (ImGui::SmallButton("Spawn") && cb.m_spawn_skeleton) {
                    cb.m_spawn_skeleton(rel);
                }
            } else if (ext == ".json" || ext == ".vgscene") {
                if (ext == ".json" && item.m_is_clysm_companion) {
                    ImGui::TextDisabled("[CLYSM] %s (auto con Rig)", fname.c_str());
                } else {
                    ImGui::Text("[SCENE] %s", fname.c_str());
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Load") && cb.m_load_scene_file) {
                        cb.m_load_scene_file(rel);
                    }
                }
            }
            ImGui::PopID();
        };

        VG_Size imported_count = 0;
        VG_Size builtin_count = 0;
        VG_Size prefab_count = 0;
        for (const auto& item : state.m_entries) {
            if (item.m_is_prefab) ++prefab_count;
            else if (item.m_is_imported) ++imported_count;
            else ++builtin_count;
        }

        ImGui::TextColored(ImVec4(1.0f, 0.80f, 0.40f, 1.0f), "Prefabs (assets/prefabs/ — %zu)", prefab_count);
        for (const auto& item : state.m_entries) {
            if (item.m_is_prefab) renderAssetRow(item);
        }
        ImGui::Separator();

        if (imported_count > 0) {
            ImGui::TextColored(ImVec4(0.55f, 0.85f, 1.0f, 1.0f), "Imported (assets/imported/ — %zu)", imported_count);
            for (const auto& item : state.m_entries) {
                if (item.m_is_imported && !item.m_is_prefab) renderAssetRow(item);
            }
            ImGui::Separator();
        }

        if (builtin_count > 0) {
            ImGui::TextDisabled("Built-in Assets (assets/ — %zu)", builtin_count);
            for (const auto& item : state.m_entries) {
                if (!item.m_is_imported && !item.m_is_prefab) renderAssetRow(item);
            }
        } else if (imported_count == 0) {
            ImGui::TextDisabled("No hay assets en assets/ ni assets/imported/. Arrastra un .glb, .gltf u .obj.");
        }
    }
    ImGui::End();

    if (!state.m_show_importer_window) {
        return;
    }

    ImGui::SetNextWindowSize(ImVec2(540.0f, 470.0f), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Asset Importer (Drag & Drop -> assets/imported/)", &state.m_show_importer_window)) {
        ImGui::PushItemWidth(-FLT_MIN);

        if (!state.m_pending_import_files.empty()) {
            ImGui::TextColored(ImVec4(0.45f, 0.92f, 0.65f, 1.0f), "Archivos listos para importar (%zu):", state.m_pending_import_files.size());
            for (VG_Size fi = 0; fi < std::min<VG_Size>(state.m_pending_import_files.size(), 4u); ++fi) {
                ImGui::BulletText("%s", state.m_pending_import_files[fi].c_str());
            }
            if (state.m_pending_import_files.size() > 4u) {
                ImGui::TextDisabled("... y %zu archivo(s) mas.", state.m_pending_import_files.size() - 4u);
            }
        } else {
            ImGui::TextDisabled("Arrastra .glb / .gltf / .obj a la ventana o indica una ruta local:");
        }

        ImGui::TextDisabled("Ruta manual (.glb / .gltf / .obj)");
        if (ImGui::InputText("##ManualImportPath", state.m_manual_import_path_buf, sizeof(state.m_manual_import_path_buf))) {
            const std::string typed(state.m_manual_import_path_buf);
            if (!typed.empty() && std::filesystem::exists(typed)) {
                state.m_pending_import_files = {typed};
                vg_probeImportAsset(typed, state.m_pending_import_probe);
            }
        }

        if (state.m_pending_import_probe.m_success) {
            const VG_Vec3 raw_dim = state.m_pending_import_probe.dimensions();
            const glm::mat3 r3(state.m_import_opts.computeRotationMatrix());
            const glm::mat3 abs_r3(
                glm::abs(r3[0]),
                glm::abs(r3[1]),
                glm::abs(r3[2])
            );
            const VG_Vec3 final_dim = (abs_r3 * raw_dim) * state.m_import_opts.sanitizedScale();
            ImGui::Separator();
            ImGui::TextWrapped(
                "Geometria: %zu verts | %zu tris | %zu bones | %zu mats",
                state.m_pending_import_probe.m_vertex_count,
                state.m_pending_import_probe.m_triangle_count,
                state.m_pending_import_probe.m_bone_count,
                state.m_pending_import_probe.m_material_count
            );
            ImGui::TextWrapped(
                "Dimension original: %.3f x %.3f x %.3f  ->  Final (m): %.3f x %.3f x %.3f",
                raw_dim.x, raw_dim.y, raw_dim.z,
                final_dim.x, final_dim.y, final_dim.z
            );
        } else if (!state.m_pending_import_probe.m_error_msg.empty()) {
            ImGui::TextColored(ImVec4(0.98f, 0.45f, 0.40f, 1.0f), "%s", state.m_pending_import_probe.m_error_msg.c_str());
        }

        ImGui::Separator();
        ImGui::TextDisabled("Presets de Escala Uniforme");
        if (ImGui::SmallButton("1.0 (m / Blender)")) state.m_import_opts.m_uniform_scale = 1.0f;
        ImGui::SameLine();
        if (ImGui::SmallButton("0.01 (cm -> m / Mixamo)")) state.m_import_opts.m_uniform_scale = 0.01f;
        ImGui::SameLine();
        if (ImGui::SmallButton("0.1 (dm -> m)")) state.m_import_opts.m_uniform_scale = 0.1f;
        ImGui::SameLine();
        if (ImGui::SmallButton("10.0")) state.m_import_opts.m_uniform_scale = 10.0f;
        ImGui::SameLine();
        if (ImGui::SmallButton("100.0")) state.m_import_opts.m_uniform_scale = 100.0f;

        ImGui::TextDisabled("Factor de escala uniforme");
        ImGui::DragFloat("##ImportUniformScale", &state.m_import_opts.m_uniform_scale, 0.01f, 0.0001f, 1000.0f, "%.4f");

        ImGui::TextDisabled("Orientacion / Conversion de Eje Vertical");
        int axis_idx = static_cast<int>(state.m_import_opts.m_up_axis);
        if (ImGui::Combo(
                "##ImportUpAxis",
                &axis_idx,
                "Y-Up (Estandar glTF / Blender Export)\0Z-Up -> Y-Up (-90 deg X / OBJ crudo)\0Invertir Frente (+180 deg Y)\0Z-Up -> Y-Up + 180 deg Y\0")) {
            state.m_import_opts.m_up_axis = static_cast<VG_AssetUpAxis>(axis_idx);
        }

        ImGui::TextDisabled("Rotacion adicional XYZ (grados)");
        ImGui::DragFloat3("##ImportExtraRot", &state.m_import_opts.m_extra_rotation_deg.x, 1.0f, -360.0f, 360.0f, "%.1f deg");

        if (ImGui::SmallButton("Reset Escala y Orientacion")) {
            state.m_import_opts.m_uniform_scale = 1.0f;
            state.m_import_opts.m_up_axis = VG_AssetUpAxis::YUpStandard;
            state.m_import_opts.m_extra_rotation_deg = VG_Vec3(0.0f);
            state.m_import_opts.m_snap_to_ground = false;
        }

        ImGui::Separator();
        ImGui::Checkbox("Apoyar base en suelo (Y = 0)", &state.m_import_opts.m_snap_to_ground);
        ImGui::Checkbox("Empaquetar .gltf externo como .glb binario", &state.m_import_opts.m_pack_gltf_to_glb);
        ImGui::Checkbox("Sobrescribir si ya existe en assets/imported/", &state.m_import_opts.m_overwrite_existing);
        ImGui::Checkbox("Spawnear automaticamente en la escena al importar", &state.m_auto_spawn);
        ImGui::Checkbox("Auto-importar futuros Drag & Drop sin abrir este dialogo", &state.m_auto_on_drop);

        ImGui::Separator();
        const bool has_target = !state.m_pending_import_files.empty() || state.m_manual_import_path_buf[0] != '\0';
        ImGui::BeginDisabled(!has_target);
        if (ImGui::Button("Importar a assets/imported/", ImVec2(260.0f, 0.0f))) {
            std::vector<std::string> targets = state.m_pending_import_files;
            if (targets.empty() && state.m_manual_import_path_buf[0] != '\0') {
                targets.emplace_back(state.m_manual_import_path_buf);
            }
            vg_runAssetsBatchImport(state, targets, cb);
            if (state.m_status_ok) {
                state.m_pending_import_files.clear();
                state.m_pending_import_probe = VG_AssetImportResult{};
                state.m_show_importer_window = false;
            }
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button("Cerrar", ImVec2(-FLT_MIN, 0.0f))) {
            state.m_pending_import_files.clear();
            state.m_show_importer_window = false;
        }

        ImGui::PopItemWidth();
    }
    ImGui::End();
}

} // namespace vg
