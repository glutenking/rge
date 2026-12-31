#pragma once

#include "vg/vg_asset_types.hpp"
#include "vg/vg_biomechanics.hpp"
#include "vg/vg_rigid_body.hpp"
#include "vg/vg_triangle_bvh.hpp"
#include "vg/vg_types.hpp"

#include <raylib.h>
#include <rlgl.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include <glm/gtc/matrix_transform.hpp>

namespace vg {

inline Matrix vg_glmToRaylibMatrix(const VG_Mat4& g) {
    Matrix m{};
    m.m0  = g[0][0]; m.m4  = g[1][0]; m.m8  = g[2][0]; m.m12 = g[3][0];
    m.m1  = g[0][1]; m.m5  = g[1][1]; m.m9  = g[2][1]; m.m13 = g[3][1];
    m.m2  = g[0][2]; m.m6  = g[1][2]; m.m10 = g[2][2]; m.m14 = g[3][2];
    m.m3  = g[0][3]; m.m7  = g[1][3]; m.m11 = g[2][3]; m.m15 = g[3][3];
    return m;
}

struct VG_PbrRenderSettings {
    bool m_enabled = true;
    bool m_shadows_enabled = true;
    float m_exposure = 1.04f;
    float m_shadow_bias = 0.0008f;
    float m_shadow_extent_m = 14.0f;
    float m_ambient_strength = 0.42f;
    float m_normal_strength = 1.0f;
    float m_sss_strength = 1.0f;       // Multiplicador global de Subsurface Scattering (piel/músculo)
    float m_rim_strength = 0.30f;      // Luz de contorno de estudio para profundidad escultórica
    bool m_point_light_enabled = true;
    VG_Vec3 m_point_light_pos{1.9f, 2.3f, 2.5f};
    VG_Vec3 m_point_light_rgb{1.0f, 0.88f, 0.74f};
    float m_point_light_intensity = 3.0f;
};

// Capas anatómicas visibles del humano biomecánico en el renderizador PBR
struct VG_AnatomyLayerSettings {
    int m_skin_mode = 1; // 0 = Oculta (Écorché puro), 1 = Malla X-Ray translúcida, 2 = Piel sólida PBR
    bool m_show_bones = true;
    bool m_show_muscles = true;
    bool m_show_tendons = true;
    bool m_show_ligaments = true;
    bool m_show_physics_fibers = false; // Opcional: mostrar fibras XPBD esquemáticas además de mallas esculpidas
};

struct VG_PbrSubMeshGpu {
    Mesh m_mesh{};
    VG_SignedIndex m_material_index = -1;
    std::string m_material_name_lower;
    std::vector<VG_Index> m_src_indices; // Para actualizar vértices skinned dinámicamente
    bool m_uploaded = false;
};

namespace detail {

inline void computeTriangleTangent(
    const VG_Vec3& p0, const VG_Vec3& p1, const VG_Vec3& p2,
    const VG_Vec2& uv0, const VG_Vec2& uv1, const VG_Vec2& uv2,
    const VG_Vec3& nrm,
    VG_Vec4& out_tan
) {
    const VG_Vec3 e1 = p1 - p0;
    const VG_Vec3 e2 = p2 - p0;
    const VG_Vec2 d1 = uv1 - uv0;
    const VG_Vec2 d2 = uv2 - uv0;
    const VG_Real det = d1.x * d2.y - d1.y * d2.x;
    VG_Vec3 t(1.0f, 0.0f, 0.0f);
    VG_Real handedness = 1.0f;
    if (std::abs(det) > 1e-7f) {
        const VG_Real inv_det = 1.0f / det;
        t = (e1 * d2.y - e2 * d1.y) * inv_det;
        const VG_Vec3 b = (e2 * d1.x - e1 * d2.x) * inv_det;
        t = t - nrm * glm::dot(nrm, t);
        const VG_Real tl = glm::length(t);
        if (tl > 1e-5f) {
            t /= tl;
            handedness = (glm::dot(glm::cross(nrm, t), b) < 0.0f) ? -1.0f : 1.0f;
        } else {
            const VG_Vec3 ref = (std::abs(nrm.y) < 0.9f) ? VG_Vec3(0.0f, 1.0f, 0.0f) : VG_Vec3(1.0f, 0.0f, 0.0f);
            t = glm::normalize(glm::cross(ref, nrm));
        }
    } else {
        const VG_Vec3 ref = (std::abs(nrm.y) < 0.9f) ? VG_Vec3(0.0f, 1.0f, 0.0f) : VG_Vec3(1.0f, 0.0f, 0.0f);
        t = glm::normalize(glm::cross(ref, nrm));
    }
    out_tan = VG_Vec4(t.x, t.y, t.z, handedness);
}

inline float hash2D(int x, int y) {
    int n = x * 374761393 + y * 668265263;
    n = (n ^ (n >> 13)) * 1274126177;
    return static_cast<float>((n ^ (n >> 16)) & 0x7fffffff) / 2147483647.0f;
}

inline float valueNoise2D(float x, float y, int period_x, int period_y) {
    const int ix = static_cast<int>(std::floor(x));
    const int iy = static_cast<int>(std::floor(y));
    const float fx = x - std::floor(x);
    const float fy = y - std::floor(y);
    const float ux = fx * fx * (3.0f - 2.0f * fx);
    const float uy = fy * fy * (3.0f - 2.0f * fy);
    auto wrap = [](int v, int p) -> int { return ((v % p) + p) % p; };
    const int x0 = wrap(ix, period_x), x1 = wrap(ix + 1, period_x);
    const int y0 = wrap(iy, period_y), y1 = wrap(iy + 1, period_y);
    const float a = hash2D(x0, y0);
    const float b = hash2D(x1, y0);
    const float c = hash2D(x0, y1);
    const float d = hash2D(x1, y1);
    return (a * (1.0f - ux) + b * ux) * (1.0f - uy) + (c * (1.0f - ux) + d * ux) * uy;
}

inline Texture2D uploadRgbaTexture(const std::vector<unsigned char>& pixels, int w, int h) {
    Image img{};
    img.data = MemAlloc(static_cast<unsigned int>(pixels.size()));
    std::memcpy(img.data, pixels.data(), pixels.size());
    img.width = w;
    img.height = h;
    img.mipmaps = 1;
    img.format = PIXELFORMAT_UNCOMPRESSED_R8G8B8A8;
    Texture2D tex = LoadTextureFromImage(img);
    GenTextureMipmaps(&tex);
    SetTextureFilter(tex, TEXTURE_FILTER_TRILINEAR);
    SetTextureWrap(tex, TEXTURE_WRAP_REPEAT);
    UnloadImage(img);
    return tex;
}

inline Texture2D buildNormalMapFromHeight(const std::vector<float>& height, int w, int h, float strength) {
    std::vector<unsigned char> rgba(static_cast<VG_Size>(w * h * 4), 255);
    auto at = [&](int x, int y) -> float {
        const int wx = ((x % w) + w) % w;
        const int wy = ((y % h) + h) % h;
        return height[static_cast<VG_Size>(wy * w + wx)];
    };
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            const float dx = (at(x + 1, y) - at(x - 1, y)) * strength;
            const float dy = (at(x, y + 1) - at(x, y - 1)) * strength;
            const VG_Vec3 n = glm::normalize(VG_Vec3(-dx, -dy, 1.0f));
            const VG_Size idx = static_cast<VG_Size>((y * w + x) * 4);
            rgba[idx + 0] = static_cast<unsigned char>(std::clamp((n.x * 0.5f + 0.5f) * 255.0f, 0.0f, 255.0f));
            rgba[idx + 1] = static_cast<unsigned char>(std::clamp((n.y * 0.5f + 0.5f) * 255.0f, 0.0f, 255.0f));
            rgba[idx + 2] = static_cast<unsigned char>(std::clamp((n.z * 0.5f + 0.5f) * 255.0f, 0.0f, 255.0f));
            rgba[idx + 3] = 255;
        }
    }
    return uploadRgbaTexture(rgba, w, h);
}

} // namespace detail

struct VG_PbrAssetGpu {
    std::vector<VG_PbrSubMeshGpu> m_submeshes;
    std::vector<Texture2D> m_textures;
    bool m_dynamic = false;
    bool m_has_anatomical_layers = false;

    void unload() {
        for (VG_PbrSubMeshGpu& sm : m_submeshes) {
            if (sm.m_uploaded) {
                UnloadMesh(sm.m_mesh);
                sm.m_uploaded = false;
            }
        }
        m_submeshes.clear();
        for (Texture2D& tex : m_textures) {
            if (tex.id != 0) {
                UnloadTexture(tex);
                tex.id = 0;
            }
        }
        m_textures.clear();
        m_has_anatomical_layers = false;
    }

    void uploadFromAsset(const VG_GlbAsset& asset, bool dynamic_skinning = false) {
        unload();
        m_dynamic = dynamic_skinning;

        // 1. Subir imágenes embebidas (.png / .jpg) a GPU (albedo, normal, metallic-roughness, AO)
        m_textures.resize(asset.m_images.size(), Texture2D{});
        for (VG_Size i = 0; i < asset.m_images.size(); ++i) {
            const VG_EmbeddedImage& img = asset.m_images[i];
            if (img.m_bytes.empty()) continue;
            const char* ext = ".png";
            if (img.m_mime_type.find("jpeg") != std::string::npos ||
                img.m_mime_type.find("jpg") != std::string::npos) {
                ext = ".jpg";
            }
            Image rl_img = LoadImageFromMemory(
                ext,
                img.m_bytes.data(),
                static_cast<int>(img.m_bytes.size())
            );
            if (rl_img.data != nullptr) {
                m_textures[i] = LoadTextureFromImage(rl_img);
                GenTextureMipmaps(&m_textures[i]);
                SetTextureFilter(m_textures[i], TEXTURE_FILTER_TRILINEAR);
                UnloadImage(rl_img);
            }
        }

        // 2. Subir cada submesh como Mesh no-indexado con tangentes TBN completas
        const VG_SkinnedMesh& src = asset.m_mesh;
        const bool has_uv = src.hasUvs();
        const bool has_nrm = src.hasNormals();
        const bool has_col = src.hasColors();
        const bool has_tan = (src.m_tangents.size() == src.m_positions.size() && !src.m_tangents.empty());

        auto buildSub = [&](VG_Index idx_offset, VG_Index idx_count, VG_SignedIndex mat_idx) {
            const VG_Index tri_count = idx_count / 3;
            if (tri_count == 0) return;

            VG_PbrSubMeshGpu sm{};
            sm.m_material_index = mat_idx;
            if (mat_idx >= 0 && static_cast<VG_Size>(mat_idx) < asset.m_materials.size()) {
                sm.m_material_name_lower = detail::toLowerCopy(asset.m_materials[static_cast<VG_Size>(mat_idx)].m_name);
                if (sm.m_material_name_lower.find("muscle") != std::string::npos ||
                    sm.m_material_name_lower.find("skeleton") != std::string::npos ||
                    sm.m_material_name_lower.find("tendon") != std::string::npos) {
                    m_has_anatomical_layers = true;
                }
            }

            const VG_Index vcount = tri_count * 3;
            sm.m_src_indices.resize(vcount);

            sm.m_mesh.vertexCount = static_cast<int>(vcount);
            sm.m_mesh.triangleCount = static_cast<int>(tri_count);
            sm.m_mesh.vertices = static_cast<float*>(MemAlloc(static_cast<unsigned int>(vcount * 3 * sizeof(float))));
            sm.m_mesh.normals = static_cast<float*>(MemAlloc(static_cast<unsigned int>(vcount * 3 * sizeof(float))));
            sm.m_mesh.texcoords = static_cast<float*>(MemAlloc(static_cast<unsigned int>(vcount * 2 * sizeof(float))));
            sm.m_mesh.colors = static_cast<unsigned char*>(MemAlloc(static_cast<unsigned int>(vcount * 4 * sizeof(unsigned char))));
            sm.m_mesh.tangents = static_cast<float*>(MemAlloc(static_cast<unsigned int>(vcount * 4 * sizeof(float))));

            for (VG_Index t = 0; t < tri_count; ++t) {
                const VG_Index k0 = t * 3 + 0;
                const VG_Index k1 = t * 3 + 1;
                const VG_Index k2 = t * 3 + 2;
                const VG_Index i0 = src.m_indices[idx_offset + k0];
                const VG_Index i1 = src.m_indices[idx_offset + k1];
                const VG_Index i2 = src.m_indices[idx_offset + k2];
                const VG_Index is[3] = {i0, i1, i2};

                VG_Vec3 ps[3];
                VG_Vec3 ns[3];
                VG_Vec2 uvs[3];
                for (int c = 0; c < 3; ++c) {
                    const VG_Index si = is[c];
                    sm.m_src_indices[t * 3 + static_cast<VG_Index>(c)] = si;
                    ps[c] = (si < src.m_positions.size()) ? src.m_positions[si] : VG_Vec3(0.0f);
                    ns[c] = (has_nrm && si < src.m_normals.size()) ? src.m_normals[si] : VG_Vec3(0.0f, 1.0f, 0.0f);
                    uvs[c] = (has_uv && si < src.m_uvs.size()) ? src.m_uvs[si] : VG_Vec2(0.0f);
                }

                for (int c = 0; c < 3; ++c) {
                    const VG_Index k = t * 3 + static_cast<VG_Index>(c);
                    sm.m_mesh.vertices[k * 3 + 0] = ps[c].x;
                    sm.m_mesh.vertices[k * 3 + 1] = ps[c].y;
                    sm.m_mesh.vertices[k * 3 + 2] = ps[c].z;
                    sm.m_mesh.normals[k * 3 + 0] = ns[c].x;
                    sm.m_mesh.normals[k * 3 + 1] = ns[c].y;
                    sm.m_mesh.normals[k * 3 + 2] = ns[c].z;
                    sm.m_mesh.texcoords[k * 2 + 0] = uvs[c].x;
                    sm.m_mesh.texcoords[k * 2 + 1] = uvs[c].y;
                    const VG_Vec4 vc = (has_col && is[c] < src.m_colors.size()) ? src.m_colors[is[c]] : VG_Vec4(1.0f);
                    sm.m_mesh.colors[k * 4 + 0] = static_cast<unsigned char>(std::clamp(vc.r * 255.0f + 0.5f, 0.0f, 255.0f));
                    sm.m_mesh.colors[k * 4 + 1] = static_cast<unsigned char>(std::clamp(vc.g * 255.0f + 0.5f, 0.0f, 255.0f));
                    sm.m_mesh.colors[k * 4 + 2] = static_cast<unsigned char>(std::clamp(vc.b * 255.0f + 0.5f, 0.0f, 255.0f));
                    sm.m_mesh.colors[k * 4 + 3] = static_cast<unsigned char>(std::clamp(vc.a * 255.0f + 0.5f, 0.0f, 255.0f));

                    VG_Vec4 tan_v;
                    if (has_tan && is[c] < src.m_tangents.size()) {
                        tan_v = src.m_tangents[is[c]];
                    } else {
                        detail::computeTriangleTangent(ps[0], ps[1], ps[2], uvs[0], uvs[1], uvs[2], ns[c], tan_v);
                    }
                    sm.m_mesh.tangents[k * 4 + 0] = tan_v.x;
                    sm.m_mesh.tangents[k * 4 + 1] = tan_v.y;
                    sm.m_mesh.tangents[k * 4 + 2] = tan_v.z;
                    sm.m_mesh.tangents[k * 4 + 3] = tan_v.w;
                }
            }

            UploadMesh(&sm.m_mesh, dynamic_skinning);
            sm.m_uploaded = true;
            m_submeshes.push_back(std::move(sm));
        };

        if (!src.m_submeshes.empty()) {
            for (const VG_SubMesh& sub : src.m_submeshes) {
                buildSub(sub.m_index_offset, sub.m_index_count, sub.m_material_index);
            }
        } else {
            buildSub(0, static_cast<VG_Index>(src.m_indices.size()), -1);
        }
    }

    // Actualiza en vivo los buffers VBO de posición, normal y tangentes TBN tras el skinning en CPU
    void updateDynamicVertices(
        const std::vector<VG_Vec3>& positions,
        const std::vector<VG_Vec3>& normals
    ) {
        if (!m_dynamic) return;
        const bool has_nrm = (normals.size() == positions.size());
        for (VG_PbrSubMeshGpu& sm : m_submeshes) {
            if (!sm.m_uploaded) continue;
            const VG_Size vcount = sm.m_src_indices.size();
            for (VG_Size k = 0; k < vcount; ++k) {
                const VG_Index src_i = sm.m_src_indices[k];
                if (src_i >= positions.size()) continue;
                const VG_Vec3& p = positions[src_i];
                sm.m_mesh.vertices[k * 3 + 0] = p.x;
                sm.m_mesh.vertices[k * 3 + 1] = p.y;
                sm.m_mesh.vertices[k * 3 + 2] = p.z;
                if (has_nrm) {
                    const VG_Vec3& n = normals[src_i];
                    sm.m_mesh.normals[k * 3 + 0] = n.x;
                    sm.m_mesh.normals[k * 3 + 1] = n.y;
                    sm.m_mesh.normals[k * 3 + 2] = n.z;
                }
            }
            if (sm.m_mesh.tangents != nullptr && sm.m_mesh.texcoords != nullptr) {
                for (VG_Size k = 0; k + 2 < vcount; k += 3) {
                    const VG_Vec3 p0(sm.m_mesh.vertices[(k + 0) * 3 + 0], sm.m_mesh.vertices[(k + 0) * 3 + 1], sm.m_mesh.vertices[(k + 0) * 3 + 2]);
                    const VG_Vec3 p1(sm.m_mesh.vertices[(k + 1) * 3 + 0], sm.m_mesh.vertices[(k + 1) * 3 + 1], sm.m_mesh.vertices[(k + 1) * 3 + 2]);
                    const VG_Vec3 p2(sm.m_mesh.vertices[(k + 2) * 3 + 0], sm.m_mesh.vertices[(k + 2) * 3 + 1], sm.m_mesh.vertices[(k + 2) * 3 + 2]);
                    const VG_Vec2 uv0(sm.m_mesh.texcoords[(k + 0) * 2 + 0], sm.m_mesh.texcoords[(k + 0) * 2 + 1]);
                    const VG_Vec2 uv1(sm.m_mesh.texcoords[(k + 1) * 2 + 0], sm.m_mesh.texcoords[(k + 1) * 2 + 1]);
                    const VG_Vec2 uv2(sm.m_mesh.texcoords[(k + 2) * 2 + 0], sm.m_mesh.texcoords[(k + 2) * 2 + 1]);
                    for (VG_Size c = 0; c < 3; ++c) {
                        const VG_Size idx = k + c;
                        const VG_Vec3 nrm = has_nrm
                            ? VG_Vec3(sm.m_mesh.normals[idx * 3 + 0], sm.m_mesh.normals[idx * 3 + 1], sm.m_mesh.normals[idx * 3 + 2])
                            : VG_Vec3(0.0f, 1.0f, 0.0f);
                        VG_Vec4 tv;
                        detail::computeTriangleTangent(p0, p1, p2, uv0, uv1, uv2, nrm, tv);
                        sm.m_mesh.tangents[idx * 4 + 0] = tv.x;
                        sm.m_mesh.tangents[idx * 4 + 1] = tv.y;
                        sm.m_mesh.tangents[idx * 4 + 2] = tv.z;
                        sm.m_mesh.tangents[idx * 4 + 3] = tv.w;
                    }
                }
            }
            UpdateMeshBuffer(sm.m_mesh, 0, sm.m_mesh.vertices, static_cast<int>(vcount * 3 * sizeof(float)), 0);
            if (has_nrm) {
                UpdateMeshBuffer(sm.m_mesh, 2, sm.m_mesh.normals, static_cast<int>(vcount * 3 * sizeof(float)), 0);
            }
            if (sm.m_mesh.tangents != nullptr && sm.m_mesh.vboId[4] != 0) {
                UpdateMeshBuffer(sm.m_mesh, 4, sm.m_mesh.tangents, static_cast<int>(vcount * 4 * sizeof(float)), 0);
            }
        }
    }
};

// Renderizador PBR avanzado desacoplado:
// Cook-Torrance GGX + Normal Maps (TBN) + Metallic-Roughness + AO + Subsurface Scattering (SSS)
// + 16-tap Poisson PCF Soft Shadows (2048x2048) + IBL Hemisférico + Rim Studio + ACES Tone Mapping.
class VG_PbrRenderer {
public:
    bool init(int shadow_resolution = 2048) {
        if (m_initialized) return true;
        m_shadow_size = shadow_resolution;

        static const char* kShadowVs = R"(#version 330
in vec3 vertexPosition;
uniform mat4 matModel;
uniform mat4 uLightVP;
void main() {
    gl_Position = uLightVP * matModel * vec4(vertexPosition, 1.0);
}
)";
        static const char* kShadowFs = R"(#version 330
out vec4 finalColor;
void main() {
    finalColor = vec4(1.0);
}
)";

        static const char* kPbrVs = R"(#version 330
in vec3 vertexPosition;
in vec2 vertexTexCoord;
in vec3 vertexNormal;
in vec4 vertexTangent;
in vec4 vertexColor;

uniform mat4 mvp;
uniform mat4 matModel;
uniform mat4 matNormal;
uniform mat4 uLightVP;

out vec3 vWorldPos;
out vec3 vNormal;
out vec3 vTangent;
out float vTangentSign;
out vec2 vTexCoord;
out vec4 vColor;
out vec4 vLightSpacePos;

void main() {
    vec4 wp = matModel * vec4(vertexPosition, 1.0);
    vWorldPos = wp.xyz;
    mat3 nmat = mat3(matNormal);
    vec3 wn = nmat * vertexNormal;
    vNormal = (length(wn) > 1e-5) ? normalize(wn) : vec3(0.0, 1.0, 0.0);
    vec3 wt = mat3(matModel) * vertexTangent.xyz;
    vTangent = (length(wt) > 1e-5) ? normalize(wt) : vec3(1.0, 0.0, 0.0);
    vTangentSign = (abs(vertexTangent.w) > 0.1) ? vertexTangent.w : 1.0;
    vTexCoord = vertexTexCoord;
    vColor = vertexColor;
    vLightSpacePos = uLightVP * wp;
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}
)";

        static const char* kPbrFs = R"(#version 330
in vec3 vWorldPos;
in vec3 vNormal;
in vec3 vTangent;
in float vTangentSign;
in vec2 vTexCoord;
in vec4 vColor;
in vec4 vLightSpacePos;

uniform sampler2D texture0;       // Albedo / BaseColor
uniform sampler2D uNormalMap;     // Tangent-space Normal Map
uniform sampler2D uMetRoughMap;   // glTF Metallic-Roughness (G=rough, B=metal)
uniform sampler2D uOcclusionMap;  // Ambient Occlusion (R=AO)
uniform sampler2D uShadowMap;     // 2048x2048 Depth Shadow Map

uniform int uUseAlbedoMap;
uniform int uUseNormalMap;
uniform int uUseMetRoughMap;
uniform int uUseOcclusionMap;
uniform int uShadowsEnabled;

uniform vec4 uBaseColor;
uniform float uMetallic;
uniform float uRoughness;
uniform float uNormalScale;
uniform float uUvScale;
uniform float uSubsurface;
uniform vec3 uSubsurfaceColor;

uniform vec3 uLightDir;
uniform vec3 uLightColor;
uniform float uLightIntensity;

uniform vec3 uSkyZenith;
uniform vec3 uSkyHorizon;
uniform vec3 uGroundColor;
uniform float uAmbientStrength;
uniform float uRimStrength;

uniform int uPointLightEnabled;
uniform vec3 uPointLightPos;
uniform vec3 uPointLightColor;
uniform float uPointLightIntensity;

uniform vec3 uViewPos;
uniform float uShadowBias;
uniform float uExposure;

out vec4 finalColor;

const float PI = 3.14159265359;

const vec2 POISSON_DISK[16] = vec2[](
    vec2(-0.94201624, -0.39906216), vec2( 0.94558609, -0.76890725),
    vec2(-0.09418410, -0.92938870), vec2( 0.34495938,  0.29387760),
    vec2(-0.91588581,  0.45771432), vec2(-0.81544232, -0.87912464),
    vec2(-0.38277543,  0.27676845), vec2( 0.97484398,  0.75648379),
    vec2( 0.44323325, -0.97511554), vec2( 0.53742981, -0.47373420),
    vec2(-0.26496911, -0.41893023), vec2( 0.79197514,  0.19090188),
    vec2(-0.24188840,  0.99706507), vec2(-0.81409955,  0.91437590),
    vec2( 0.19984126,  0.78641367), vec2( 0.14383161, -0.14100790)
);

float distributionGGX(vec3 N, vec3 H, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;
    float NdotH = max(dot(N, H), 0.0);
    float denom = (NdotH * NdotH * (a2 - 1.0) + 1.0);
    return a2 / max(PI * denom * denom, 1e-5);
}

float geometrySchlickGGX(float NdotV, float roughness) {
    float r = roughness + 1.0;
    float k = (r * r) / 8.0;
    return NdotV / max(NdotV * (1.0 - k) + k, 1e-5);
}

float geometrySmith(vec3 N, vec3 V, vec3 L, float roughness) {
    return geometrySchlickGGX(max(dot(N, V), 0.0), roughness) *
           geometrySchlickGGX(max(dot(N, L), 0.0), roughness);
}

vec3 fresnelSchlick(float cosTheta, vec3 F0) {
    return F0 + (1.0 - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

vec3 fresnelSchlickRoughness(float cosTheta, vec3 F0, float roughness) {
    return F0 + (max(vec3(1.0 - roughness), F0) - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

float computeShadowPoissonPCF(vec4 lightSpacePos, vec3 N, vec3 L) {
    if (uShadowsEnabled == 0) return 0.0;
    vec3 proj = lightSpacePos.xyz / max(lightSpacePos.w, 1e-6);
    proj = proj * 0.5 + 0.5;
    if (proj.z > 1.0 || proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0) {
        return 0.0;
    }
    float ndl = max(dot(N, L), 0.0);
    float bias = max(uShadowBias * (1.0 - ndl), uShadowBias * 0.35);
    vec2 texel = 1.65 / vec2(textureSize(uShadowMap, 0));
    float shadow = 0.0;
    for (int i = 0; i < 16; ++i) {
        float pcfDepth = texture(uShadowMap, proj.xy + POISSON_DISK[i] * texel).r;
        shadow += (proj.z - bias > pcfDepth) ? 1.0 : 0.0;
    }
    return shadow / 16.0;
}

vec3 evalCookTorranceSSS(
    vec3 N, vec3 V, vec3 L, vec3 radiance,
    vec3 albedo, float metallic, float roughness, vec3 F0,
    float sss, vec3 sssColor
) {
    vec3 H = normalize(V + L);
    float NdotL = max(dot(N, L), 0.0);
    vec3 direct = vec3(0.0);
    if (NdotL > 0.0) {
        float D = distributionGGX(N, H, roughness);
        float G = geometrySmith(N, V, L, roughness);
        vec3 F = fresnelSchlick(max(dot(H, V), 0.0), F0);
        vec3 spec = (D * G * F) / max(4.0 * max(dot(N, V), 0.0) * NdotL, 1e-4);
        vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);
        direct = (kD * albedo / PI + spec) * radiance * NdotL;
    }
    // Subsurface Scattering (wrap diffuse + translucidez en contraluz) para piel y músculo vivo
    if (sss > 0.001) {
        float rawNdotL = dot(N, L);
        float wrap = max(0.0, (rawNdotL + 0.55) / 1.55);
        float scatterBand = max(0.0, wrap - NdotL) * sss;
        vec3 backDir = normalize(L + N * 0.45);
        float backlit = pow(clamp(dot(V, -backDir), 0.0, 1.0), 3.0) * sss * 0.55;
        direct += (sssColor * albedo) * radiance * (scatterBand * 0.85 + backlit);
    }
    return direct;
}

vec3 acesToneMap(vec3 x) {
    const float a = 2.51;
    const float b = 0.03;
    const float c = 2.43;
    const float d = 0.59;
    const float e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

void main() {
    vec2 uv = vTexCoord * uUvScale;
    vec3 Ng = (length(vNormal) > 1e-5) ? normalize(vNormal) : vec3(0.0, 1.0, 0.0);
    vec3 N = Ng;

    if (uUseNormalMap != 0 && uNormalScale > 0.001) {
        vec3 T = vTangent - Ng * dot(Ng, vTangent);
        float tlen = length(T);
        if (tlen > 1e-4) {
            T /= tlen;
            vec3 B = cross(Ng, T) * vTangentSign;
            mat3 TBN = mat3(T, B, Ng);
            vec3 mapN = texture(uNormalMap, uv).xyz * 2.0 - 1.0;
            mapN.xy *= uNormalScale;
            vec3 tn = TBN * mapN;
            N = (length(tn) > 1e-5) ? normalize(tn) : Ng;
        }
    }

    vec3 viewVec = uViewPos - vWorldPos;
    vec3 V = (length(viewVec) > 1e-5) ? normalize(viewVec) : vec3(0.0, 0.0, 1.0);

    vec3 albedo = uBaseColor.rgb;
    if (uUseAlbedoMap != 0) {
        albedo *= texture(texture0, uv).rgb;
    }
    albedo = pow(max(albedo, vec3(0.001)), vec3(2.2)) * max(vColor.rgb, vec3(0.001));

    float metallic = uMetallic;
    float roughness = uRoughness;
    if (uUseMetRoughMap != 0) {
        vec3 mr = texture(uMetRoughMap, uv).rgb;
        roughness *= mr.g;
        metallic *= mr.b;
    }
    metallic = clamp(metallic, 0.0, 1.0);
    roughness = clamp(roughness, 0.06, 1.0);

    float ao = 1.0;
    if (uUseOcclusionMap != 0) {
        ao = texture(uOcclusionMap, uv).r;
    }

    vec3 F0 = mix(vec3(0.04), albedo, metallic);

    // 1. Luz direccional principal (Sol / Key) + sombras suaves 16-tap Poisson PCF
    vec3 L = normalize(uLightDir);
    float shadow = computeShadowPoissonPCF(vLightSpacePos, Ng, L);
    vec3 sunRad = uLightColor * (uLightIntensity * 2.35);
    vec3 Lo = (1.0 - shadow * 0.88) * evalCookTorranceSSS(
        N, V, L, sunRad, albedo, metallic, roughness, F0, uSubsurface, uSubsurfaceColor
    );

    // 2. Luz puntual cálida de estudio/relleno
    if (uPointLightEnabled != 0) {
        vec3 toLight = uPointLightPos - vWorldPos;
        float dist = length(toLight);
        vec3 Lp = toLight / max(dist, 1e-4);
        float atten = 1.0 / (1.0 + 0.08 * dist + 0.025 * dist * dist);
        vec3 pRad = uPointLightColor * (uPointLightIntensity * atten);
        Lo += evalCookTorranceSSS(
            N, V, Lp, pRad, albedo, metallic, roughness, F0, uSubsurface * 0.75, uSubsurfaceColor
        );
    }

    // 3. Luz de contorno fría trasera (3-point studio rim para separar silueta y volumen)
    if (uRimStrength > 0.001) {
        vec3 Lrim = normalize(vec3(-L.x, 0.35, -L.z));
        float rimPow = pow(1.0 - max(dot(N, V), 0.0), 3.2);
        vec3 rimCol = mix(uSkyHorizon, vec3(0.75, 0.88, 1.0), 0.5);
        Lo += rimCol * (rimPow * uRimStrength * max(0.25, dot(N, Lrim) * 0.5 + 0.5)) * (albedo + vec3(0.15));
    }

    // 4. IBL hemisférico procedural + oclusión ambiental
    float upFactor = clamp(N.y * 0.5 + 0.5, 0.0, 1.0);
    vec3 skyDiffuse = mix(uGroundColor, mix(uSkyHorizon, uSkyZenith, clamp(N.y, 0.0, 1.0)), upFactor);
    vec3 R = reflect(-V, N);
    vec3 envSpec = (R.y >= 0.0)
        ? mix(uSkyHorizon, uSkyZenith, pow(clamp(R.y, 0.0, 1.0), 0.6))
        : mix(uSkyHorizon, uGroundColor, pow(clamp(-R.y, 0.0, 1.0), 0.5));

    vec3 F_ibl = fresnelSchlickRoughness(max(dot(N, V), 0.0), F0, roughness);
    vec3 kD_ibl = (1.0 - F_ibl) * (1.0 - metallic);
    vec3 ambient = (kD_ibl * skyDiffuse * albedo + F_ibl * envSpec * (1.0 - 0.62 * roughness)) * uAmbientStrength * ao;

    vec3 color = ambient + Lo;
    color = acesToneMap(color * uExposure);
    color = pow(color, vec3(1.0 / 2.2));
    finalColor = vec4(color, uBaseColor.a);
}
)";

        m_shadow_shader = LoadShaderFromMemory(kShadowVs, kShadowFs);
        m_pbr_shader = LoadShaderFromMemory(kPbrVs, kPbrFs);
        if (m_shadow_shader.id == 0 || m_pbr_shader.id == 0) {
            return false;
        }

        // FBO 2048x2048 para Shadow Mapping (con attachment de color mínimo para máxima completitud OpenGL 3.3)
        m_shadow_fbo = rlLoadFramebuffer();
        if (m_shadow_fbo == 0) return false;
        rlEnableFramebuffer(m_shadow_fbo);
        m_shadow_color_tex = rlLoadTexture(nullptr, m_shadow_size, m_shadow_size, RL_PIXELFORMAT_UNCOMPRESSED_GRAYSCALE, 1);
        rlFramebufferAttach(m_shadow_fbo, m_shadow_color_tex, RL_ATTACHMENT_COLOR_CHANNEL0, RL_ATTACHMENT_TEXTURE2D, 0);
        m_shadow_depth_tex = rlLoadTextureDepth(m_shadow_size, m_shadow_size, false);
        rlFramebufferAttach(m_shadow_fbo, m_shadow_depth_tex, RL_ATTACHMENT_DEPTH, RL_ATTACHMENT_TEXTURE2D, 0);
        const bool fbo_ok = rlFramebufferComplete(m_shadow_fbo);
        rlDisableFramebuffer();
        if (!fbo_ok) {
            TraceLog(LOG_WARNING, "VG_PbrRenderer: Shadow FBO incompleto; sombras desactivadas.");
        }

        // Cachear uniform locations
        m_loc_shadow_light_vp = GetShaderLocation(m_shadow_shader, "uLightVP");

        m_loc_pbr_light_vp = GetShaderLocation(m_pbr_shader, "uLightVP");
        m_loc_pbr_normal_map = GetShaderLocation(m_pbr_shader, "uNormalMap");
        m_loc_pbr_mr_map = GetShaderLocation(m_pbr_shader, "uMetRoughMap");
        m_loc_pbr_ao_map = GetShaderLocation(m_pbr_shader, "uOcclusionMap");
        m_loc_pbr_shadow_map = GetShaderLocation(m_pbr_shader, "uShadowMap");
        m_loc_pbr_use_albedo = GetShaderLocation(m_pbr_shader, "uUseAlbedoMap");
        m_loc_pbr_use_normal = GetShaderLocation(m_pbr_shader, "uUseNormalMap");
        m_loc_pbr_use_mr = GetShaderLocation(m_pbr_shader, "uUseMetRoughMap");
        m_loc_pbr_use_ao = GetShaderLocation(m_pbr_shader, "uUseOcclusionMap");
        m_loc_pbr_shadows_en = GetShaderLocation(m_pbr_shader, "uShadowsEnabled");
        m_loc_pbr_base_color = GetShaderLocation(m_pbr_shader, "uBaseColor");
        m_loc_pbr_metallic = GetShaderLocation(m_pbr_shader, "uMetallic");
        m_loc_pbr_roughness = GetShaderLocation(m_pbr_shader, "uRoughness");
        m_loc_pbr_normal_scale = GetShaderLocation(m_pbr_shader, "uNormalScale");
        m_loc_pbr_uv_scale = GetShaderLocation(m_pbr_shader, "uUvScale");
        m_loc_pbr_sss = GetShaderLocation(m_pbr_shader, "uSubsurface");
        m_loc_pbr_sss_col = GetShaderLocation(m_pbr_shader, "uSubsurfaceColor");
        m_loc_pbr_light_dir = GetShaderLocation(m_pbr_shader, "uLightDir");
        m_loc_pbr_light_col = GetShaderLocation(m_pbr_shader, "uLightColor");
        m_loc_pbr_light_int = GetShaderLocation(m_pbr_shader, "uLightIntensity");
        m_loc_pbr_sky_zen = GetShaderLocation(m_pbr_shader, "uSkyZenith");
        m_loc_pbr_sky_hor = GetShaderLocation(m_pbr_shader, "uSkyHorizon");
        m_loc_pbr_ground = GetShaderLocation(m_pbr_shader, "uGroundColor");
        m_loc_pbr_amb_str = GetShaderLocation(m_pbr_shader, "uAmbientStrength");
        m_loc_pbr_rim_str = GetShaderLocation(m_pbr_shader, "uRimStrength");
        m_loc_pbr_pt_en = GetShaderLocation(m_pbr_shader, "uPointLightEnabled");
        m_loc_pbr_pt_pos = GetShaderLocation(m_pbr_shader, "uPointLightPos");
        m_loc_pbr_pt_col = GetShaderLocation(m_pbr_shader, "uPointLightColor");
        m_loc_pbr_pt_int = GetShaderLocation(m_pbr_shader, "uPointLightIntensity");
        m_loc_pbr_view_pos = GetShaderLocation(m_pbr_shader, "uViewPos");
        m_loc_pbr_shadow_bias = GetShaderLocation(m_pbr_shader, "uShadowBias");
        m_loc_pbr_exposure = GetShaderLocation(m_pbr_shader, "uExposure");

        // Primitivas compartidas para cajas rígidas, fibras opcionales y suelo receptor de sombras
        m_box_mesh = GenMeshCube(1.0f, 1.0f, 1.0f);
        m_ground_mesh = GenMeshPlane(60.0f, 60.0f, 1, 1);
        m_sphere_mesh = GenMeshSphere(1.0f, 14, 10);
        m_cylinder_mesh = GenMeshCylinder(1.0f, 1.0f, 12);

        Image white_img = GenImageColor(2, 2, WHITE);
        m_white_tex = LoadTextureFromImage(white_img);
        UnloadImage(white_img);

        buildProceduralAnatomicalTextures();

        m_shadow_mat = LoadMaterialDefault();
        m_shadow_mat.shader = m_shadow_shader;

        m_pbr_mat = LoadMaterialDefault();
        m_pbr_mat.shader = m_pbr_shader;
        m_pbr_mat.maps[MATERIAL_MAP_DIFFUSE].texture = m_white_tex;

        m_initialized = true;
        return true;
    }

    void shutdown() {
        if (!m_initialized) return;
        UnloadMesh(m_box_mesh);
        UnloadMesh(m_ground_mesh);
        UnloadMesh(m_sphere_mesh);
        UnloadMesh(m_cylinder_mesh);
        UnloadTexture(m_white_tex);
        auto freeTex = [](Texture2D& t) { if (t.id != 0) { UnloadTexture(t); t.id = 0; } };
        freeTex(m_tex_muscle_albedo);
        freeTex(m_tex_muscle_normal);
        freeTex(m_tex_bone_albedo);
        freeTex(m_tex_bone_normal);
        freeTex(m_tex_tendon_albedo);
        freeTex(m_tex_tendon_normal);
        freeTex(m_tex_skin_albedo);
        freeTex(m_tex_skin_normal);

        m_shadow_mat.shader = Shader{};
        m_pbr_mat.shader = Shader{};
        UnloadShader(m_shadow_shader);
        UnloadShader(m_pbr_shader);
        if (m_shadow_color_tex != 0) {
            rlUnloadTexture(m_shadow_color_tex);
            m_shadow_color_tex = 0;
        }
        if (m_shadow_depth_tex != 0) {
            rlUnloadTexture(m_shadow_depth_tex);
            m_shadow_depth_tex = 0;
        }
        if (m_shadow_fbo != 0) {
            rlUnloadFramebuffer(m_shadow_fbo);
            m_shadow_fbo = 0;
        }
        m_initialized = false;
    }

    bool isInitialized() const { return m_initialized; }

    void beginShadowPass(
        const VG_EnvironmentSettings& env,
        const VG_PbrRenderSettings& cfg,
        const VG_Vec3& focus_center
    ) {
        if (!m_initialized) return;
        const VG_Real slen = glm::length(env.m_sun_dir);
        const VG_Vec3 ldir = (slen > 1e-4f) ? (env.m_sun_dir / slen) : glm::normalize(VG_Vec3(0.45f, 0.78f, 0.42f));
        const VG_Vec3 light_pos = focus_center + ldir * 28.0f;
        const VG_Vec3 up = (std::abs(ldir.y) > 0.96f) ? VG_Vec3(0.0f, 0.0f, 1.0f) : VG_Vec3(0.0f, 1.0f, 0.0f);
        const VG_Mat4 light_view = glm::lookAt(light_pos, focus_center, up);
        const float ext = std::max(4.0f, cfg.m_shadow_extent_m);
        const VG_Mat4 light_proj = glm::ortho(-ext, ext, -ext, ext, 1.0f, 85.0f);
        m_light_vp = light_proj * light_view;
        m_light_vp_rl = vg_glmToRaylibMatrix(m_light_vp);

        rlDrawRenderBatchActive();
        rlEnableFramebuffer(m_shadow_fbo);
        rlViewport(0, 0, m_shadow_size, m_shadow_size);
        rlClearScreenBuffers();
        rlEnableDepthTest();

        SetShaderValueMatrix(m_shadow_shader, m_loc_shadow_light_vp, m_light_vp_rl);
    }

    void endShadowPass() {
        if (!m_initialized) return;
        rlDrawRenderBatchActive();
        rlDisableFramebuffer();
    }

    void beginMainPass(
        const Camera3D& camera,
        const VG_EnvironmentSettings& env,
        const VG_PbrRenderSettings& cfg
    ) {
        if (!m_initialized) return;
        m_cur_cfg = cfg;
        const VG_Real slen = glm::length(env.m_sun_dir);
        const VG_Vec3 ldir = (slen > 1e-4f) ? (env.m_sun_dir / slen) : glm::normalize(VG_Vec3(0.45f, 0.78f, 0.42f));
        const float view_pos[3] = { camera.position.x, camera.position.y, camera.position.z };
        const float sun_col[3] = { 1.0f, 0.96f, 0.90f };
        const int shadows_en = cfg.m_shadows_enabled ? 1 : 0;
        const int pt_en = cfg.m_point_light_enabled ? 1 : 0;

        SetShaderValueMatrix(m_pbr_shader, m_loc_pbr_light_vp, m_light_vp_rl);
        SetShaderValue(m_pbr_shader, m_loc_pbr_shadows_en, &shadows_en, SHADER_UNIFORM_INT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_light_dir, &ldir.x, SHADER_UNIFORM_VEC3);
        SetShaderValue(m_pbr_shader, m_loc_pbr_light_col, sun_col, SHADER_UNIFORM_VEC3);
        SetShaderValue(m_pbr_shader, m_loc_pbr_light_int, &env.m_sun_intensity, SHADER_UNIFORM_FLOAT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_sky_zen, &env.m_sky_zenith_rgb.x, SHADER_UNIFORM_VEC3);
        SetShaderValue(m_pbr_shader, m_loc_pbr_sky_hor, &env.m_sky_horizon_rgb.x, SHADER_UNIFORM_VEC3);
        SetShaderValue(m_pbr_shader, m_loc_pbr_ground, &env.m_ground_rgb.x, SHADER_UNIFORM_VEC3);
        SetShaderValue(m_pbr_shader, m_loc_pbr_amb_str, &cfg.m_ambient_strength, SHADER_UNIFORM_FLOAT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_rim_str, &cfg.m_rim_strength, SHADER_UNIFORM_FLOAT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_pt_en, &pt_en, SHADER_UNIFORM_INT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_pt_pos, &cfg.m_point_light_pos.x, SHADER_UNIFORM_VEC3);
        SetShaderValue(m_pbr_shader, m_loc_pbr_pt_col, &cfg.m_point_light_rgb.x, SHADER_UNIFORM_VEC3);
        SetShaderValue(m_pbr_shader, m_loc_pbr_pt_int, &cfg.m_point_light_intensity, SHADER_UNIFORM_FLOAT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_view_pos, view_pos, SHADER_UNIFORM_VEC3);
        SetShaderValue(m_pbr_shader, m_loc_pbr_shadow_bias, &cfg.m_shadow_bias, SHADER_UNIFORM_FLOAT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_exposure, &cfg.m_exposure, SHADER_UNIFORM_FLOAT);

        // Asignar slots fijos de texturas
        const int slot_nrm = 1;
        const int slot_mr = 2;
        const int slot_ao = 3;
        const int slot_shadow = 10;
        SetShaderValue(m_pbr_shader, m_loc_pbr_normal_map, &slot_nrm, SHADER_UNIFORM_INT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_mr_map, &slot_mr, SHADER_UNIFORM_INT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_ao_map, &slot_ao, SHADER_UNIFORM_INT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_shadow_map, &slot_shadow, SHADER_UNIFORM_INT);

        rlActiveTextureSlot(slot_shadow);
        rlEnableTexture(m_shadow_depth_tex);
        rlActiveTextureSlot(0);
    }

    void drawGroundPlane(VG_Real ground_y_m) {
        if (!m_initialized) return;
        bindSimpleMaterial(VG_Vec4(0.24f, 0.26f, 0.30f, 1.0f), 0.05f, 0.84f, 0.0f, VG_Vec3(0.0f));
        ensureShadowMapBound();
        const VG_Mat4 model = glm::translate(VG_Mat4(1.0f), VG_Vec3(0.0f, ground_y_m - 0.002f, 0.0f));
        DrawMesh(m_ground_mesh, m_pbr_mat, vg_glmToRaylibMatrix(model));
    }

    void drawRigidBodies(const VG_RigidBodySystem& bodies, bool shadow_pass, bool skip_grouped_bones = false) {
        if (!m_initialized) return;
        for (VG_Size i = 0; i < bodies.size(); ++i) {
            if (skip_grouped_bones && i < bodies.m_no_collide_group.size() && bodies.m_no_collide_group[i] >= 0) {
                continue;
            }
            const VG_Mat4 t = glm::translate(VG_Mat4(1.0f), bodies.m_positions[i]);
            const VG_Mat4 r = glm::mat4_cast(bodies.m_orientations[i]);
            const VG_Mat4 s = glm::scale(VG_Mat4(1.0f), bodies.m_half_extents[i] * 2.0f);
            const Matrix xf = vg_glmToRaylibMatrix(t * r * s);
            if (shadow_pass) {
                DrawMesh(m_box_mesh, m_shadow_mat, xf);
            } else {
                const bool is_static = (bodies.m_inv_masses[i] <= 0.0f);
                const bool sleeping = (bodies.m_is_sleeping[i] != 0);
                const VG_Vec4 col = is_static
                    ? VG_Vec4(0.42f, 0.45f, 0.50f, 1.0f)
                    : (sleeping ? VG_Vec4(0.32f, 0.62f, 0.46f, 1.0f) : VG_Vec4(0.86f, 0.58f, 0.22f, 1.0f));
                bindSimpleMaterial(col, is_static ? 0.15f : 0.35f, is_static ? 0.68f : 0.38f, 0.0f, VG_Vec3(0.0f));
                ensureShadowMapBound();
                DrawMesh(m_box_mesh, m_pbr_mat, xf);
            }
        }
    }

    // Dibuja cualquier asset .glb (Blender o anatómico multi-capa) con soporte completo de:
    // Albedo Map, Normal Map (TBN), Metallic-Roughness Map, Occlusion Map y Subsurface Scattering (SSS).
    void drawAssetGpu(
        const VG_PbrAssetGpu& gpu,
        const VG_GlbAsset& asset,
        const VG_Vec3& world_offset,
        bool shadow_pass,
        const VG_AnatomyLayerSettings* layer_filter = nullptr,
        float muscle_heat = 0.0f
    ) {
        if (!m_initialized) return;
        const Matrix xf = vg_glmToRaylibMatrix(glm::translate(VG_Mat4(1.0f), world_offset));

        for (const VG_PbrSubMeshGpu& sm : gpu.m_submeshes) {
            if (!sm.m_uploaded) continue;

            const std::string& mname = sm.m_material_name_lower;
            const bool is_skin = (mname.find("skin") != std::string::npos);
            const bool is_bone = (mname.find("skeleton") != std::string::npos || mname.find("bone") != std::string::npos);
            const bool is_muscle = (mname.find("muscle") != std::string::npos);
            const bool is_tendon = (mname.find("tendon") != std::string::npos || mname.find("ligament") != std::string::npos);

            if (layer_filter != nullptr && gpu.m_has_anatomical_layers) {
                if (layer_filter->m_skin_mode == 2 && !is_skin && !layer_filter->m_show_physics_fibers) continue;
                if (is_skin && layer_filter->m_skin_mode != 2) continue;
                if (is_bone && !layer_filter->m_show_bones) continue;
                if (is_muscle && !layer_filter->m_show_muscles) continue;
                if (is_tendon && !layer_filter->m_show_tendons) continue;
            }

            if (shadow_pass) {
                DrawMesh(sm.m_mesh, m_shadow_mat, xf);
                continue;
            }

            VG_Vec4 col(0.75f, 0.76f, 0.78f, 1.0f);
            float metal = 0.05f;
            float rough = 0.55f;
            float sss = 0.0f;
            VG_Vec3 sss_col(0.88f, 0.24f, 0.14f);
            float uv_scale = 1.0f;
            float nrm_scale = m_cur_cfg.m_normal_strength;

            int use_albedo = 0;
            int use_normal = 0;
            int use_mr = 0;
            int use_ao = 0;
            Texture2D albedo_tex = m_white_tex;
            Texture2D normal_tex = m_white_tex;
            Texture2D mr_tex = m_white_tex;
            Texture2D ao_tex = m_white_tex;

            if (sm.m_material_index >= 0 && static_cast<VG_Size>(sm.m_material_index) < asset.m_materials.size()) {
                const VG_PbrMaterial& mat = asset.m_materials[static_cast<VG_Size>(sm.m_material_index)];
                col = mat.m_base_color_factor;
                metal = mat.m_metallic_factor;
                rough = mat.m_roughness_factor;

                auto getEmb = [&](VG_SignedIndex img_idx, Texture2D& dst, int& flag) {
                    if (img_idx >= 0 && static_cast<VG_Size>(img_idx) < gpu.m_textures.size() &&
                        gpu.m_textures[static_cast<VG_Size>(img_idx)].id != 0) {
                        dst = gpu.m_textures[static_cast<VG_Size>(img_idx)];
                        flag = 1;
                    }
                };
                getEmb(mat.m_base_color_image, albedo_tex, use_albedo);
                getEmb(mat.m_normal_image, normal_tex, use_normal);
                getEmb(mat.m_metallic_roughness_image, mr_tex, use_mr);
                getEmb(mat.m_occlusion_image, ao_tex, use_ao);
            }

            // Enriquecer capas anatómicas con texturas PBR + Normal Maps + SSS si el .glb no trae mapas embebidos
            if (is_muscle) {
                sss = 0.42f * m_cur_cfg.m_sss_strength;
                sss_col = VG_Vec3(0.92f, 0.18f, 0.10f);
                col.r = std::min(1.0f, col.r + 0.18f * muscle_heat);
                col.g = std::min(1.0f, col.g + 0.08f * muscle_heat);
                uv_scale = 3.0f;
                if (!use_albedo && m_tex_muscle_albedo.id != 0) { albedo_tex = m_tex_muscle_albedo; use_albedo = 1; }
                if (!use_normal && m_tex_muscle_normal.id != 0) { normal_tex = m_tex_muscle_normal; use_normal = 1; nrm_scale *= 1.15f; }
            } else if (is_bone) {
                sss = 0.06f * m_cur_cfg.m_sss_strength;
                sss_col = VG_Vec3(0.90f, 0.80f, 0.62f);
                uv_scale = 2.5f;
                if (!use_albedo && m_tex_bone_albedo.id != 0) { albedo_tex = m_tex_bone_albedo; use_albedo = 1; }
                if (!use_normal && m_tex_bone_normal.id != 0) { normal_tex = m_tex_bone_normal; use_normal = 1; nrm_scale *= 0.75f; }
            } else if (is_tendon) {
                sss = 0.18f * m_cur_cfg.m_sss_strength;
                sss_col = VG_Vec3(0.95f, 0.78f, 0.68f);
                uv_scale = 3.5f;
                if (!use_albedo && m_tex_tendon_albedo.id != 0) { albedo_tex = m_tex_tendon_albedo; use_albedo = 1; }
                if (!use_normal && m_tex_tendon_normal.id != 0) { normal_tex = m_tex_tendon_normal; use_normal = 1; nrm_scale *= 0.90f; }
            } else if (is_skin) {
                sss = 0.56f * m_cur_cfg.m_sss_strength;
                sss_col = VG_Vec3(0.90f, 0.28f, 0.16f);
                uv_scale = 4.0f;
                if (!use_albedo && m_tex_skin_albedo.id != 0) { albedo_tex = m_tex_skin_albedo; use_albedo = 1; }
                if (!use_normal && m_tex_skin_normal.id != 0) { normal_tex = m_tex_skin_normal; use_normal = 1; nrm_scale *= 0.45f; }
            }

            SetShaderValue(m_pbr_shader, m_loc_pbr_base_color, &col.x, SHADER_UNIFORM_VEC4);
            SetShaderValue(m_pbr_shader, m_loc_pbr_metallic, &metal, SHADER_UNIFORM_FLOAT);
            SetShaderValue(m_pbr_shader, m_loc_pbr_roughness, &rough, SHADER_UNIFORM_FLOAT);
            SetShaderValue(m_pbr_shader, m_loc_pbr_normal_scale, &nrm_scale, SHADER_UNIFORM_FLOAT);
            SetShaderValue(m_pbr_shader, m_loc_pbr_uv_scale, &uv_scale, SHADER_UNIFORM_FLOAT);
            SetShaderValue(m_pbr_shader, m_loc_pbr_sss, &sss, SHADER_UNIFORM_FLOAT);
            SetShaderValue(m_pbr_shader, m_loc_pbr_sss_col, &sss_col.x, SHADER_UNIFORM_VEC3);
            SetShaderValue(m_pbr_shader, m_loc_pbr_use_albedo, &use_albedo, SHADER_UNIFORM_INT);
            SetShaderValue(m_pbr_shader, m_loc_pbr_use_normal, &use_normal, SHADER_UNIFORM_INT);
            SetShaderValue(m_pbr_shader, m_loc_pbr_use_mr, &use_mr, SHADER_UNIFORM_INT);
            SetShaderValue(m_pbr_shader, m_loc_pbr_use_ao, &use_ao, SHADER_UNIFORM_INT);

            rlActiveTextureSlot(1);
            rlEnableTexture(normal_tex.id);
            rlActiveTextureSlot(2);
            rlEnableTexture(mr_tex.id);
            rlActiveTextureSlot(3);
            rlEnableTexture(ao_tex.id);
            ensureShadowMapBound();

            m_pbr_mat.maps[MATERIAL_MAP_DIFFUSE].texture = albedo_tex;
            DrawMesh(sm.m_mesh, m_pbr_mat, xf);
        }
    }

    // Dibuja ligamentos articulares activos y (opcionalmente) fibras XPBD sobre personajes sin mallas anatómicas esculpidas
    void drawAnatomicalPhysicsExtras(
        const VG_RigidBodySystem& bodies,
        const VG_BiomechSystem& biomech,
        const VG_BiomechRigBinding& binding,
        const VG_AnatomyLayerSettings& layers,
        bool has_sculpted_layers,
        bool shadow_pass
    ) {
        if (!m_initialized || !binding.m_active) return;
        const VG_Size bcount = bodies.size();

        auto orientYToDir = [](const VG_Vec3& dir) -> VG_Quat {
            const VG_Vec3 ref_y(0.0f, 1.0f, 0.0f);
            const VG_Real d = glm::dot(ref_y, dir);
            if (d < -0.999f) return glm::angleAxis(3.14159265f, VG_Vec3(1.0f, 0.0f, 0.0f));
            if (d > 0.999f) return VG_Quat(1.0f, 0.0f, 0.0f, 0.0f);
            return glm::angleAxis(std::acos(std::clamp(d, -1.0f, 1.0f)), glm::normalize(glm::cross(ref_y, dir)));
        };

        auto drawCylinderSeg = [&](const VG_Vec3& p0, const VG_Vec3& p1, float radius) {
            const VG_Vec3 diff = p1 - p0;
            const float len = glm::length(diff);
            if (len < 1e-4f) return;
            const VG_Mat4 m = glm::translate(VG_Mat4(1.0f), p0) *
                glm::mat4_cast(orientYToDir(diff / len)) *
                glm::scale(VG_Mat4(1.0f), VG_Vec3(radius, len, radius));
            if (!shadow_pass) {
                ensureShadowMapBound();
            }
            DrawMesh(m_cylinder_mesh, shadow_pass ? m_shadow_mat : m_pbr_mat, vg_glmToRaylibMatrix(m));
        };

        // Ligamentos capsulares dinámicos (siempre reflejan tensión/strain real en las articulaciones)
        if (layers.m_show_ligaments && (!has_sculpted_layers || layers.m_skin_mode != 2 || layers.m_show_physics_fibers)) {
            for (const VG_LigamentConstraint& lig : biomech.m_ligaments) {
                if (lig.m_torn != 0 || lig.m_body_a >= bcount || lig.m_body_b >= bcount) continue;
                const VG_Vec3 pa = bodies.m_positions[lig.m_body_a] + bodies.m_orientations[lig.m_body_a] * lig.m_local_anchor_a;
                const VG_Vec3 pb = bodies.m_positions[lig.m_body_b] + bodies.m_orientations[lig.m_body_b] * lig.m_local_anchor_b;
                if (!shadow_pass) {
                    const float st = std::clamp(lig.m_current_strain / 0.35f, 0.0f, 1.0f);
                    bindSimpleMaterial(
                        VG_Vec4(0.88f + 0.12f * st, 0.78f * (1.0f - 0.72f * st), 0.48f * (1.0f - st), 1.0f),
                        0.02f, 0.48f, 0.12f * m_cur_cfg.m_sss_strength, VG_Vec3(0.95f, 0.6f, 0.3f)
                    );
                }
                drawCylinderSeg(pa, pb, 0.0030f);
            }
        }

        // Tendones físicos dedicados (solo si el asset no trae mallas esculpidas o el usuario activa fibras XPBD)
        if (layers.m_show_tendons && (!has_sculpted_layers || layers.m_show_physics_fibers)) {
            for (const VG_TendonConstraint& ten : biomech.m_tendons) {
                if (ten.m_ruptured != 0 || ten.m_body_a >= bcount || ten.m_body_b >= bcount) continue;
                const VG_Vec3 pa = bodies.m_positions[ten.m_body_a] + bodies.m_orientations[ten.m_body_a] * ten.m_local_anchor_a;
                const VG_Vec3 pb = bodies.m_positions[ten.m_body_b] + bodies.m_orientations[ten.m_body_b] * ten.m_local_anchor_b;
                if (!shadow_pass) {
                    const float st = std::clamp(ten.m_current_strain / 0.25f, 0.0f, 1.0f);
                    bindSimpleMaterial(
                        VG_Vec4(0.94f, 0.91f - 0.25f * st, 0.84f - 0.50f * st, 1.0f),
                        0.03f, 0.32f, 0.15f * m_cur_cfg.m_sss_strength, VG_Vec3(0.95f, 0.75f, 0.65f)
                    );
                }
                drawCylinderSeg(pa, pb, ten.m_radius_m);
            }
        }

        // Fallback de cilindros/elipsoides para personajes de Blender externos sin capas internas esculpidas
        if (!has_sculpted_layers || layers.m_show_physics_fibers) {
            if (layers.m_show_bones) {
                if (!shadow_pass) {
                    bindSimpleMaterial(VG_Vec4(0.90f, 0.86f, 0.76f, 1.0f), 0.02f, 0.48f, 0.05f, VG_Vec3(0.9f, 0.8f, 0.6f));
                }
                for (VG_Size i = 0; i < binding.m_bone_to_rigid.size(); ++i) {
                    const VG_Index r_idx = binding.m_bone_to_rigid[i];
                    if (r_idx >= bcount) continue;
                    const VG_Vec3 bpos = bodies.m_positions[r_idx];
                    const VG_Quat bq = bodies.m_orientations[r_idx];
                    const VG_Vec3 p_head = bpos + bq * binding.m_bone_local_head[i];
                    const VG_Vec3 p_tail = bpos + bq * binding.m_bone_local_tail[i];
                    const float r = (i < binding.m_bone_shaft_radius_m.size()) ? binding.m_bone_shaft_radius_m[i] : 0.015f;
                    drawCylinderSeg(p_head, p_tail, r);
                }
            }
            if (layers.m_show_muscles) {
                for (const VG_MuscleFiberConstraint& mus : biomech.m_muscles) {
                    if (mus.m_body_a >= bcount || mus.m_body_b >= bcount) continue;
                    const VG_Vec3 pa = bodies.m_positions[mus.m_body_a] + bodies.m_orientations[mus.m_body_a] * mus.m_local_origin_a;
                    const VG_Vec3 pb = bodies.m_positions[mus.m_body_b] + bodies.m_orientations[mus.m_body_b] * mus.m_local_insert_b;
                    const float act = std::clamp(mus.m_activation, 0.0f, 1.0f);
                    if (!shadow_pass) {
                        bindSimpleMaterial(
                            VG_Vec4(0.68f + 0.28f * act, 0.14f + 0.16f * act, 0.12f, 1.0f),
                            0.04f, 0.36f, 0.35f * m_cur_cfg.m_sss_strength, VG_Vec3(0.92f, 0.18f, 0.10f)
                        );
                    }
                    drawCylinderSeg(pa, pb, mus.m_belly_radius_m * 0.45f * (1.0f + 0.25f * act));
                }
            }
        }
    }

private:
    void ensureShadowMapBound() const {
        if (!m_initialized || m_shadow_depth_tex == 0) return;
        rlActiveTextureSlot(10);
        rlEnableTexture(m_shadow_depth_tex);
        rlActiveTextureSlot(0);
    }

    void bindSimpleMaterial(const VG_Vec4& col, float metal, float rough, float sss, const VG_Vec3& sss_col) {
        const int zero = 0;
        const float one = 1.0f;
        SetShaderValue(m_pbr_shader, m_loc_pbr_base_color, &col.x, SHADER_UNIFORM_VEC4);
        SetShaderValue(m_pbr_shader, m_loc_pbr_metallic, &metal, SHADER_UNIFORM_FLOAT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_roughness, &rough, SHADER_UNIFORM_FLOAT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_normal_scale, &one, SHADER_UNIFORM_FLOAT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_uv_scale, &one, SHADER_UNIFORM_FLOAT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_sss, &sss, SHADER_UNIFORM_FLOAT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_sss_col, &sss_col.x, SHADER_UNIFORM_VEC3);
        SetShaderValue(m_pbr_shader, m_loc_pbr_use_albedo, &zero, SHADER_UNIFORM_INT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_use_normal, &zero, SHADER_UNIFORM_INT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_use_mr, &zero, SHADER_UNIFORM_INT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_use_ao, &zero, SHADER_UNIFORM_INT);
        m_pbr_mat.maps[MATERIAL_MAP_DIFFUSE].texture = m_white_tex;
    }

    // Genera texturas anatómicas PBR 256x256 en memoria (fibras musculares estriadas, hueso poroso,
    // colágeno tendinoso y micro-relieve de piel) con sus Normal Maps correspondientes.
    void buildProceduralAnatomicalTextures() {
        constexpr int S = 256;
        std::vector<unsigned char> rgba(static_cast<VG_Size>(S * S * 4), 255);
        std::vector<float> height(static_cast<VG_Size>(S * S), 0.0f);

        // 1. Músculo estriado longitudinal (miofibrillas paralelas a V + septos de fascia blanquecinos)
        for (int y = 0; y < S; ++y) {
            for (int x = 0; x < S; ++x) {
                const float u = static_cast<float>(x) / static_cast<float>(S);
                const float v = static_cast<float>(y) / static_cast<float>(S);
                const float warp = detail::valueNoise2D(u * 8.0f, v * 4.0f, 8, 4) * 0.14f;
                const float fiber1 = std::sin((u + warp) * 6.2831853f * 36.0f) * 0.5f + 0.5f;
                const float fiber2 = std::sin((u + warp * 0.6f) * 6.2831853f * 14.0f) * 0.5f + 0.5f;
                const float macro = detail::valueNoise2D(u * 12.0f, v * 6.0f, 12, 6);
                const float fascia = std::pow(fiber2, 5.0f) * 0.35f;
                const float h = fiber1 * 0.45f + fiber2 * 0.35f + macro * 0.20f;
                height[static_cast<VG_Size>(y * S + x)] = h;

                const VG_Size idx = static_cast<VG_Size>((y * S + x) * 4);
                // Estriación en luminancia cálida neutra para modular el color base carmesí del material sin saturarlo a rojo neón
                const float r = std::clamp(0.76f + 0.18f * fiber1 + fascia * 0.24f, 0.0f, 1.0f);
                const float g = std::clamp(0.62f + 0.20f * fiber1 + fascia * 0.36f, 0.0f, 1.0f);
                const float b = std::clamp(0.60f + 0.20f * fiber1 + fascia * 0.36f, 0.0f, 1.0f);
                rgba[idx + 0] = static_cast<unsigned char>(r * 255.0f);
                rgba[idx + 1] = static_cast<unsigned char>(g * 255.0f);
                rgba[idx + 2] = static_cast<unsigned char>(b * 255.0f);
                rgba[idx + 3] = 255;
            }
        }
        m_tex_muscle_albedo = detail::uploadRgbaTexture(rgba, S, S);
        m_tex_muscle_normal = detail::buildNormalMapFromHeight(height, S, S, 4.2f);

        // 2. Hueso cortical poroso (marfil orgánico con veta fina y micro-poros)
        for (int y = 0; y < S; ++y) {
            for (int x = 0; x < S; ++x) {
                const float u = static_cast<float>(x) / static_cast<float>(S);
                const float v = static_cast<float>(y) / static_cast<float>(S);
                const float n1 = detail::valueNoise2D(u * 16.0f, v * 8.0f, 16, 8);
                const float n2 = detail::valueNoise2D(u * 48.0f, v * 24.0f, 48, 24);
                const float h = n1 * 0.65f + n2 * 0.35f;
                height[static_cast<VG_Size>(y * S + x)] = h;
                const float shade = 0.84f + 0.16f * h;
                const VG_Size idx = static_cast<VG_Size>((y * S + x) * 4);
                rgba[idx + 0] = static_cast<unsigned char>(std::clamp(shade * 248.0f, 0.0f, 255.0f));
                rgba[idx + 1] = static_cast<unsigned char>(std::clamp(shade * 238.0f, 0.0f, 255.0f));
                rgba[idx + 2] = static_cast<unsigned char>(std::clamp(shade * 214.0f, 0.0f, 255.0f));
                rgba[idx + 3] = 255;
            }
        }
        m_tex_bone_albedo = detail::uploadRgbaTexture(rgba, S, S);
        m_tex_bone_normal = detail::buildNormalMapFromHeight(height, S, S, 2.2f);

        // 3. Tendón / Fascia colágena (haces fibrosos paralelos nacarados)
        for (int y = 0; y < S; ++y) {
            for (int x = 0; x < S; ++x) {
                const float u = static_cast<float>(x) / static_cast<float>(S);
                const float v = static_cast<float>(y) / static_cast<float>(S);
                const float crimp = std::sin(v * 6.2831853f * 18.0f) * 0.06f;
                const float strand = std::sin((u + crimp) * 6.2831853f * 42.0f) * 0.5f + 0.5f;
                const float n = detail::valueNoise2D(u * 20.0f, v * 12.0f, 20, 12);
                const float h = strand * 0.72f + n * 0.28f;
                height[static_cast<VG_Size>(y * S + x)] = h;
                const float s = 0.86f + 0.14f * h;
                const VG_Size idx = static_cast<VG_Size>((y * S + x) * 4);
                rgba[idx + 0] = static_cast<unsigned char>(std::clamp(s * 246.0f, 0.0f, 255.0f));
                rgba[idx + 1] = static_cast<unsigned char>(std::clamp(s * 240.0f, 0.0f, 255.0f));
                rgba[idx + 2] = static_cast<unsigned char>(std::clamp(s * 232.0f, 0.0f, 255.0f));
                rgba[idx + 3] = 255;
            }
        }
        m_tex_tendon_albedo = detail::uploadRgbaTexture(rgba, S, S);
        m_tex_tendon_normal = detail::buildNormalMapFromHeight(height, S, S, 3.0f);

        // 4. Piel humana (variación dérmica cálida + micro-poros finos)
        for (int y = 0; y < S; ++y) {
            for (int x = 0; x < S; ++x) {
                const float u = static_cast<float>(x) / static_cast<float>(S);
                const float v = static_cast<float>(y) / static_cast<float>(S);
                const float broad = detail::valueNoise2D(u * 8.0f, v * 8.0f, 8, 8);
                const float pores = detail::valueNoise2D(u * 64.0f, v * 64.0f, 64, 64);
                const float h = broad * 0.35f + pores * 0.65f;
                height[static_cast<VG_Size>(y * S + x)] = h;
                const VG_Size idx = static_cast<VG_Size>((y * S + x) * 4);
                rgba[idx + 0] = static_cast<unsigned char>(std::clamp((0.92f + 0.08f * broad) * 255.0f, 0.0f, 255.0f));
                rgba[idx + 1] = static_cast<unsigned char>(std::clamp((0.88f + 0.09f * broad) * 255.0f, 0.0f, 255.0f));
                rgba[idx + 2] = static_cast<unsigned char>(std::clamp((0.86f + 0.08f * broad) * 255.0f, 0.0f, 255.0f));
                rgba[idx + 3] = 255;
            }
        }
        m_tex_skin_albedo = detail::uploadRgbaTexture(rgba, S, S);
        m_tex_skin_normal = detail::buildNormalMapFromHeight(height, S, S, 1.8f);
    }

    bool m_initialized = false;
    int m_shadow_size = 2048;
    unsigned int m_shadow_fbo = 0;
    unsigned int m_shadow_color_tex = 0;
    unsigned int m_shadow_depth_tex = 0;

    VG_PbrRenderSettings m_cur_cfg{};
    Shader m_shadow_shader{};
    Shader m_pbr_shader{};
    Material m_shadow_mat{};
    Material m_pbr_mat{};
    Mesh m_box_mesh{};
    Mesh m_ground_mesh{};
    Mesh m_sphere_mesh{};
    Mesh m_cylinder_mesh{};
    Texture2D m_white_tex{};

    Texture2D m_tex_muscle_albedo{};
    Texture2D m_tex_muscle_normal{};
    Texture2D m_tex_bone_albedo{};
    Texture2D m_tex_bone_normal{};
    Texture2D m_tex_tendon_albedo{};
    Texture2D m_tex_tendon_normal{};
    Texture2D m_tex_skin_albedo{};
    Texture2D m_tex_skin_normal{};

    VG_Mat4 m_light_vp{1.0f};
    Matrix m_light_vp_rl{};

    int m_loc_shadow_light_vp = -1;
    int m_loc_pbr_light_vp = -1;
    int m_loc_pbr_normal_map = -1;
    int m_loc_pbr_mr_map = -1;
    int m_loc_pbr_ao_map = -1;
    int m_loc_pbr_shadow_map = -1;
    int m_loc_pbr_use_albedo = -1;
    int m_loc_pbr_use_normal = -1;
    int m_loc_pbr_use_mr = -1;
    int m_loc_pbr_use_ao = -1;
    int m_loc_pbr_shadows_en = -1;
    int m_loc_pbr_base_color = -1;
    int m_loc_pbr_metallic = -1;
    int m_loc_pbr_roughness = -1;
    int m_loc_pbr_normal_scale = -1;
    int m_loc_pbr_uv_scale = -1;
    int m_loc_pbr_sss = -1;
    int m_loc_pbr_sss_col = -1;
    int m_loc_pbr_light_dir = -1;
    int m_loc_pbr_light_col = -1;
    int m_loc_pbr_light_int = -1;
    int m_loc_pbr_sky_zen = -1;
    int m_loc_pbr_sky_hor = -1;
    int m_loc_pbr_ground = -1;
    int m_loc_pbr_amb_str = -1;
    int m_loc_pbr_rim_str = -1;
    int m_loc_pbr_pt_en = -1;
    int m_loc_pbr_pt_pos = -1;
    int m_loc_pbr_pt_col = -1;
    int m_loc_pbr_pt_int = -1;
    int m_loc_pbr_view_pos = -1;
    int m_loc_pbr_shadow_bias = -1;
    int m_loc_pbr_exposure = -1;
};

} // namespace vg
