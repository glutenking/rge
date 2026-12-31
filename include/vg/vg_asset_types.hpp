#pragma once

#include "vg/vg_types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <glm/gtc/matrix_transform.hpp>

namespace vg {

struct VG_EmbeddedImage {
    std::string m_name;
    std::string m_mime_type;
    std::vector<uint8_t> m_bytes;
};

struct VG_PbrMaterial {
    std::string m_name;
    VG_Vec4 m_base_color_factor = VG_Vec4(1.0f);
    VG_Real m_metallic_factor = 0.0f;
    VG_Real m_roughness_factor = 0.5f;
    VG_Vec3 m_emissive_factor = VG_Vec3(0.0f);
    VG_SignedIndex m_base_color_image = -1;
    VG_SignedIndex m_metallic_roughness_image = -1;
    VG_SignedIndex m_normal_image = -1;
    VG_SignedIndex m_occlusion_image = -1;
    VG_SignedIndex m_emissive_image = -1;
    bool m_double_sided = false;
};

struct VG_SubMesh {
    VG_Index m_index_offset = 0;
    VG_Index m_index_count = 0;
    VG_SignedIndex m_material_index = -1;
};

// Malla completa orientada a datos (SoA) con soporte para PBR y Skinning (Blender glTF 2.0)
struct VG_SkinnedMesh {
    std::vector<VG_Vec3> m_positions;
    std::vector<VG_Vec3> m_normals;
    std::vector<VG_Vec2> m_uvs;
    std::vector<VG_Vec4> m_colors;
    std::vector<VG_Vec4> m_tangents;
    std::vector<VG_UVec4> m_joint_indices;
    std::vector<VG_Vec4> m_joint_weights;
    std::vector<VG_Index> m_indices;
    std::vector<VG_SubMesh> m_submeshes;

    bool hasNormals() const { return m_normals.size() == m_positions.size() && !m_positions.empty(); }
    bool hasUvs() const { return m_uvs.size() == m_positions.size() && !m_positions.empty(); }
    bool hasColors() const { return m_colors.size() == m_positions.size() && !m_positions.empty(); }
    bool hasSkinning() const {
        return m_joint_indices.size() == m_positions.size() &&
               m_joint_weights.size() == m_positions.size() &&
               !m_positions.empty();
    }

    void clear() {
        m_positions.clear();
        m_normals.clear();
        m_uvs.clear();
        m_colors.clear();
        m_tangents.clear();
        m_joint_indices.clear();
        m_joint_weights.clear();
        m_indices.clear();
        m_submeshes.clear();
    }
};

struct VG_GlbNode {
    std::string m_name;
    VG_SignedIndex m_parent = -1;
    std::vector<VG_Index> m_children;
    VG_Vec3 m_translation = VG_Vec3(0.0f);
    VG_Quat m_rotation = VG_Quat(1.0f, 0.0f, 0.0f, 0.0f);
    VG_Vec3 m_scale = VG_Vec3(1.0f);
    VG_Mat4 m_local_matrix = VG_Mat4(1.0f);
    bool m_has_matrix = false;
    VG_SignedIndex m_mesh_index = -1;
    VG_SignedIndex m_skin_index = -1;

    VG_Mat4 localTransform() const {
        if (m_has_matrix) {
            return m_local_matrix;
        }
        const VG_Mat4 t = glm::translate(VG_Mat4(1.0f), m_translation);
        const VG_Mat4 r = glm::mat4_cast(m_rotation);
        const VG_Mat4 s = glm::scale(VG_Mat4(1.0f), m_scale);
        return t * r * s;
    }
};

struct VG_Bone {
    std::string m_name;
    VG_SignedIndex m_parent_bone = -1;
    VG_Index m_node_index = 0;
    VG_Vec3 m_rest_local_translation = VG_Vec3(0.0f);
    VG_Quat m_rest_local_rotation = VG_Quat(1.0f, 0.0f, 0.0f, 0.0f);
    VG_Vec3 m_rest_local_scale = VG_Vec3(1.0f);
    VG_Mat4 m_rest_local_matrix = VG_Mat4(1.0f);
    VG_Mat4 m_inverse_bind_matrix = VG_Mat4(1.0f);
    VG_Vec3 m_rest_world_head = VG_Vec3(0.0f);
    VG_Real m_length_m = 0.0f;
};

struct VG_Armature {
    std::string m_name;
    std::vector<VG_Bone> m_bones;
    std::vector<VG_Index> m_eval_order; // Orden topológico padre-antes-que-hijo

    bool empty() const { return m_bones.empty(); }
    VG_Size boneCount() const { return m_bones.size(); }

    void clear() {
        m_name.clear();
        m_bones.clear();
        m_eval_order.clear();
    }

    // Construye el orden topológico O(N) y rompe cualquier ciclo padre-hijo malformado
    void buildEvalOrder() {
        const VG_Size n = m_bones.size();
        m_eval_order.clear();
        m_eval_order.reserve(n);
        std::vector<uint8_t> visited(n, 0);

        for (VG_Size iter = 0; iter < n && m_eval_order.size() < n; ++iter) {
            bool progress = false;
            for (VG_Size i = 0; i < n; ++i) {
                if (visited[i]) continue;
                const VG_SignedIndex p = m_bones[i].m_parent_bone;
                if (p == static_cast<VG_SignedIndex>(i)) {
                    m_bones[i].m_parent_bone = -1;
                }
                const VG_SignedIndex safe_p = m_bones[i].m_parent_bone;
                if (safe_p < 0 || static_cast<VG_Size>(safe_p) >= n || visited[static_cast<VG_Size>(safe_p)]) {
                    visited[i] = 1;
                    m_eval_order.push_back(static_cast<VG_Index>(i));
                    progress = true;
                }
            }
            if (!progress) {
                // Ciclo detectado: romperlo en el primer hueso sin visitar para evitar explosión exponencial
                for (VG_Size i = 0; i < n; ++i) {
                    if (!visited[i]) {
                        m_bones[i].m_parent_bone = -1;
                        visited[i] = 1;
                        m_eval_order.push_back(static_cast<VG_Index>(i));
                        break;
                    }
                }
            }
        }
    }

    // Inicializa transforms locales con la pose de reposo (bind pose)
    void fillRestLocalPose(std::vector<VG_Mat4>& out_local) const {
        out_local.resize(m_bones.size());
        for (VG_Size i = 0; i < m_bones.size(); ++i) {
            out_local[i] = m_bones[i].m_rest_local_matrix;
        }
    }

    // Cinemática directa (FK): calcula matrices globales a partir de transforms locales
    void computeGlobalTransforms(
        const std::vector<VG_Mat4>& local_pose,
        std::vector<VG_Mat4>& out_global
    ) const {
        const VG_Size n = m_bones.size();
        if (local_pose.size() < n) return;
        if (out_global.size() != n) {
            out_global.resize(n, VG_Mat4(1.0f));
        }
        if (m_eval_order.size() == n) {
            for (VG_Index idx : m_eval_order) {
                if (idx >= n) continue;
                const VG_SignedIndex p = m_bones[idx].m_parent_bone;
                if (p >= 0 && static_cast<VG_Size>(p) < n && static_cast<VG_Index>(p) != idx) {
                    out_global[idx] = out_global[static_cast<VG_Size>(p)] * local_pose[idx];
                } else {
                    out_global[idx] = local_pose[idx];
                }
            }
        } else {
            std::fill(out_global.begin(), out_global.end(), VG_Mat4(1.0f));
            for (VG_Size i = 0; i < n; ++i) {
                const VG_SignedIndex p = m_bones[i].m_parent_bone;
                if (p >= 0 && static_cast<VG_Size>(p) < i) {
                    out_global[i] = out_global[static_cast<VG_Size>(p)] * local_pose[i];
                } else {
                    out_global[i] = local_pose[i];
                }
            }
        }
    }

    // Calcula matrices de skinning (global[i] * inverseBind[i]) sin asignaciones si out_skin ya tiene tamaño N
    void computeSkinMatrices(
        const std::vector<VG_Mat4>& global_pose,
        std::vector<VG_Mat4>& out_skin
    ) const {
        const VG_Size n = m_bones.size();
        if (global_pose.size() < n) return;
        if (out_skin.size() != n) {
            out_skin.resize(n, VG_Mat4(1.0f));
        }
        for (VG_Size i = 0; i < n; ++i) {
            out_skin[i] = global_pose[i] * m_bones[i].m_inverse_bind_matrix;
        }
    }
};

enum class VG_GlbAnimPath : uint8_t {
    Translation = 0,
    Rotation    = 1,
    Scale       = 2
};

struct VG_GlbAnimChannel {
    VG_Index m_node_index = 0;
    VG_SignedIndex m_bone_index = -1;
    VG_GlbAnimPath m_path = VG_GlbAnimPath::Translation;
    std::vector<VG_Real> m_times_sec;
    std::vector<VG_Vec3> m_vec3_values;
    std::vector<VG_Quat> m_quat_values;
};

struct VG_GlbAnimation {
    std::string m_name;
    VG_Real m_duration_sec = 0.0f;
    std::vector<VG_GlbAnimChannel> m_channels;
};

struct VG_GlbAsset {
    std::string m_source_path;
    VG_SkinnedMesh m_mesh;
    std::vector<VG_PbrMaterial> m_materials;
    std::vector<VG_EmbeddedImage> m_images;
    std::vector<VG_GlbNode> m_nodes;
    VG_Armature m_armature;
    std::vector<VG_GlbAnimation> m_animations;

    bool hasArmature() const { return !m_armature.empty(); }
    bool hasMaterials() const { return !m_materials.empty(); }
    bool hasAnimations() const { return !m_animations.empty(); }

    void clear() {
        m_source_path.clear();
        m_mesh.clear();
        m_materials.clear();
        m_images.clear();
        m_nodes.clear();
        m_armature.clear();
        m_animations.clear();
    }
};

// Recalcula normales suaves de vértice si el archivo no incluía el atributo NORMAL
// (umbral invariante a escala pequeña en mm/cm).
inline void vg_computeSmoothNormals(VG_SkinnedMesh& mesh) {
    const VG_Size vcount = mesh.m_positions.size();
    mesh.m_normals.assign(vcount, VG_Vec3(0.0f));
    for (VG_Size i = 0; i + 2 < mesh.m_indices.size(); i += 3) {
        const VG_Index i0 = mesh.m_indices[i];
        const VG_Index i1 = mesh.m_indices[i + 1];
        const VG_Index i2 = mesh.m_indices[i + 2];
        if (i0 >= vcount || i1 >= vcount || i2 >= vcount) continue;
        const VG_Vec3 e1 = mesh.m_positions[i1] - mesh.m_positions[i0];
        const VG_Vec3 e2 = mesh.m_positions[i2] - mesh.m_positions[i0];
        const VG_Vec3 fn = glm::cross(e1, e2);
        mesh.m_normals[i0] += fn;
        mesh.m_normals[i1] += fn;
        mesh.m_normals[i2] += fn;
    }
    for (VG_Vec3& n : mesh.m_normals) {
        const VG_Real len_sq = glm::dot(n, n);
        n = (len_sq > 1e-24f) ? (n / std::sqrt(len_sq)) : VG_Vec3(0.0f, 1.0f, 0.0f);
    }
}

// Linear Blend Skinning (LBS) en CPU usando matriz inversa-transpuesta para normales exactas bajo escala no uniforme.
// Sin asignaciones dinámicas si los buffers de salida ya están dimensionados.
inline void vg_skinMeshCpu(
    const VG_SkinnedMesh& mesh,
    const std::vector<VG_Mat4>& skin_matrices,
    std::vector<VG_Vec3>& out_positions,
    std::vector<VG_Vec3>& out_normals
) {
    const VG_Size vcount = mesh.m_positions.size();
    if (out_positions.size() != vcount) {
        out_positions.resize(vcount);
    }
    const bool do_normals = mesh.hasNormals();
    if (do_normals) {
        if (out_normals.size() != vcount) {
            out_normals.resize(vcount);
        }
    } else {
        out_normals.clear();
    }

    if (!mesh.hasSkinning() || skin_matrices.empty()) {
        for (VG_Size i = 0; i < vcount; ++i) {
            out_positions[i] = mesh.m_positions[i];
            if (do_normals) out_normals[i] = mesh.m_normals[i];
        }
        return;
    }

    const VG_Size mcount = skin_matrices.size();
    for (VG_Size i = 0; i < vcount; ++i) {
        const VG_UVec4 j = mesh.m_joint_indices[i];
        const VG_Vec4 w = mesh.m_joint_weights[i];
        const VG_Vec4 p4(mesh.m_positions[i], 1.0f);

        VG_Vec3 pos(0.0f);
        glm::mat3 lin(0.0f);
        VG_Real w_sum = 0.0f;

        const VG_Index ji[4] = { j.x, j.y, j.z, j.w };
        const VG_Real wi[4] = { w.x, w.y, w.z, w.w };

        for (int k = 0; k < 4; ++k) {
            if (!(wi[k] > 0.0f) || ji[k] >= mcount) continue;
            const VG_Mat4& m = skin_matrices[ji[k]];
            pos += wi[k] * VG_Vec3(m * p4);
            if (do_normals) {
                lin += wi[k] * glm::mat3(m);
            }
            w_sum += wi[k];
        }

        if (w_sum > 1e-6f) {
            out_positions[i] = pos / w_sum;
            if (do_normals) {
                const VG_Real det = glm::determinant(lin);
                if (std::isfinite(det) && std::abs(det) > 1e-8f) {
                    const VG_Vec3 tn = glm::transpose(glm::inverse(lin)) * mesh.m_normals[i];
                    const VG_Real nlen_sq = glm::dot(tn, tn);
                    out_normals[i] = (std::isfinite(nlen_sq) && nlen_sq > 1e-12f)
                        ? (tn / std::sqrt(nlen_sq))
                        : mesh.m_normals[i];
                } else {
                    out_normals[i] = mesh.m_normals[i];
                }
            }
        } else {
            out_positions[i] = mesh.m_positions[i];
            if (do_normals) out_normals[i] = mesh.m_normals[i];
        }
    }
}

} // namespace vg
