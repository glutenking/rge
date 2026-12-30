#pragma once

#include "vg/vg_asset_types.hpp"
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
    float m_exposure = 1.12f;
    float m_shadow_bias = 0.0018f;
    float m_shadow_extent_m = 22.0f;
    float m_ambient_strength = 0.55f;
    bool m_point_light_enabled = true;
    VG_Vec3 m_point_light_pos{2.5f, 3.8f, 3.5f};
    VG_Vec3 m_point_light_rgb{1.0f, 0.84f, 0.66f};
    float m_point_light_intensity = 12.0f;
};

struct VG_PbrSubMeshGpu {
    Mesh m_mesh{};
    VG_SignedIndex m_material_index = -1;
    std::vector<VG_Index> m_src_indices; // Para actualizar vértices skinned dinámicamente
    bool m_uploaded = false;
};

struct VG_PbrAssetGpu {
    std::vector<VG_PbrSubMeshGpu> m_submeshes;
    std::vector<Texture2D> m_textures;
    bool m_dynamic = false;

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
    }

    void uploadFromAsset(const VG_GlbAsset& asset, bool dynamic_skinning = false) {
        unload();
        m_dynamic = dynamic_skinning;

        // 1. Subir imágenes embebidas (.png / .jpg) a GPU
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

        // 2. Subir cada submesh como Mesh no-indexado (soporta >65k vértices y skinning rápido)
        const VG_SkinnedMesh& src = asset.m_mesh;
        const bool has_uv = src.hasUvs();
        const bool has_nrm = src.hasNormals();

        auto buildSub = [&](VG_Index idx_offset, VG_Index idx_count, VG_SignedIndex mat_idx) {
            const VG_Index tri_count = idx_count / 3;
            if (tri_count == 0) return;

            VG_PbrSubMeshGpu sm{};
            sm.m_material_index = mat_idx;
            const VG_Index vcount = tri_count * 3;
            sm.m_src_indices.resize(vcount);

            sm.m_mesh.vertexCount = static_cast<int>(vcount);
            sm.m_mesh.triangleCount = static_cast<int>(tri_count);
            sm.m_mesh.vertices = static_cast<float*>(MemAlloc(static_cast<unsigned int>(vcount * 3 * sizeof(float))));
            sm.m_mesh.normals = static_cast<float*>(MemAlloc(static_cast<unsigned int>(vcount * 3 * sizeof(float))));
            sm.m_mesh.texcoords = static_cast<float*>(MemAlloc(static_cast<unsigned int>(vcount * 2 * sizeof(float))));

            for (VG_Index k = 0; k < vcount; ++k) {
                const VG_Index src_i = src.m_indices[idx_offset + k];
                sm.m_src_indices[k] = src_i;
                const VG_Vec3 p = (src_i < src.m_positions.size()) ? src.m_positions[src_i] : VG_Vec3(0.0f);
                const VG_Vec3 n = (has_nrm && src_i < src.m_normals.size()) ? src.m_normals[src_i] : VG_Vec3(0.0f, 1.0f, 0.0f);
                const VG_Vec2 uv = (has_uv && src_i < src.m_uvs.size()) ? src.m_uvs[src_i] : VG_Vec2(0.0f);

                sm.m_mesh.vertices[k * 3 + 0] = p.x;
                sm.m_mesh.vertices[k * 3 + 1] = p.y;
                sm.m_mesh.vertices[k * 3 + 2] = p.z;
                sm.m_mesh.normals[k * 3 + 0] = n.x;
                sm.m_mesh.normals[k * 3 + 1] = n.y;
                sm.m_mesh.normals[k * 3 + 2] = n.z;
                sm.m_mesh.texcoords[k * 2 + 0] = uv.x;
                sm.m_mesh.texcoords[k * 2 + 1] = uv.y;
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

    // Actualiza en vivo los buffers VBO de posición y normal tras el skinning en CPU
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
            UpdateMeshBuffer(sm.m_mesh, 0, sm.m_mesh.vertices, static_cast<int>(vcount * 3 * sizeof(float)), 0);
            if (has_nrm) {
                UpdateMeshBuffer(sm.m_mesh, 2, sm.m_mesh.normals, static_cast<int>(vcount * 3 * sizeof(float)), 0);
            }
        }
    }
};

// Renderizador PBR en tiempo real desacoplado (Cook-Torrance + PCF Soft Shadows + Sky IBL + ACES)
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

uniform mat4 mvp;
uniform mat4 matModel;
uniform mat4 matNormal;
uniform mat4 uLightVP;

out vec3 vWorldPos;
out vec3 vNormal;
out vec2 vTexCoord;
out vec4 vLightSpacePos;

void main() {
    vec4 wp = matModel * vec4(vertexPosition, 1.0);
    vWorldPos = wp.xyz;
    vNormal = normalize(mat3(matNormal) * vertexNormal);
    vTexCoord = vertexTexCoord;
    vLightSpacePos = uLightVP * wp;
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}
)";

        static const char* kPbrFs = R"(#version 330
in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vTexCoord;
in vec4 vLightSpacePos;

uniform sampler2D texture0;
uniform sampler2D uShadowMap;
uniform int uUseAlbedoMap;
uniform int uShadowsEnabled;

uniform vec4 uBaseColor;
uniform float uMetallic;
uniform float uRoughness;

uniform vec3 uLightDir;
uniform vec3 uLightColor;
uniform float uLightIntensity;

uniform vec3 uSkyZenith;
uniform vec3 uSkyHorizon;
uniform vec3 uGroundColor;
uniform float uAmbientStrength;

uniform int uPointLightEnabled;
uniform vec3 uPointLightPos;
uniform vec3 uPointLightColor;
uniform float uPointLightIntensity;

uniform vec3 uViewPos;
uniform float uShadowBias;
uniform float uExposure;

out vec4 finalColor;

const float PI = 3.14159265359;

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

float computeShadowPCF(vec4 lightSpacePos, vec3 N, vec3 L) {
    if (uShadowsEnabled == 0) return 0.0;
    vec3 proj = lightSpacePos.xyz / max(lightSpacePos.w, 1e-6);
    proj = proj * 0.5 + 0.5;
    if (proj.z > 1.0 || proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0) {
        return 0.0;
    }
    float bias = max(uShadowBias * (1.0 - max(dot(N, L), 0.0)), uShadowBias * 0.35);
    vec2 texel = 1.0 / vec2(textureSize(uShadowMap, 0));
    float shadow = 0.0;
    for (int x = -1; x <= 1; ++x) {
        for (int y = -1; y <= 1; ++y) {
            float pcfDepth = texture(uShadowMap, proj.xy + vec2(x, y) * texel).r;
            shadow += (proj.z - bias > pcfDepth) ? 1.0 : 0.0;
        }
    }
    return shadow / 9.0;
}

vec3 evalCookTorrance(vec3 N, vec3 V, vec3 L, vec3 radiance, vec3 albedo, float metallic, float roughness, vec3 F0) {
    vec3 H = normalize(V + L);
    float NdotL = max(dot(N, L), 0.0);
    if (NdotL <= 0.0) return vec3(0.0);

    float D = distributionGGX(N, H, roughness);
    float G = geometrySmith(N, V, L, roughness);
    vec3 F = fresnelSchlick(max(dot(H, V), 0.0), F0);

    vec3 spec = (D * G * F) / max(4.0 * max(dot(N, V), 0.0) * NdotL, 1e-4);
    vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);
    return (kD * albedo / PI + spec) * radiance * NdotL;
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
    vec3 N = normalize(vNormal);
    vec3 V = normalize(uViewPos - vWorldPos);

    vec3 albedo = uBaseColor.rgb;
    if (uUseAlbedoMap != 0) {
        albedo *= texture(texture0, vTexCoord).rgb;
    }
    // Pasar de sRGB a espacio lineal
    albedo = pow(max(albedo, vec3(0.001)), vec3(2.2));

    float metallic = clamp(uMetallic, 0.0, 1.0);
    float roughness = clamp(uRoughness, 0.06, 1.0);
    vec3 F0 = mix(vec3(0.04), albedo, metallic);

    // 1. Luz direccional solar + sombra PCF suave 3x3
    vec3 L = normalize(uLightDir);
    float shadow = computeShadowPCF(vLightSpacePos, N, L);
    vec3 sunRad = uLightColor * (uLightIntensity * 2.4);
    vec3 Lo = (1.0 - shadow) * evalCookTorrance(N, V, L, sunRad, albedo, metallic, roughness, F0);

    // 2. Luz puntual de relleno/acento (profundidad cinematográfica)
    if (uPointLightEnabled != 0) {
        vec3 toLight = uPointLightPos - vWorldPos;
        float dist = length(toLight);
        vec3 Lp = toLight / max(dist, 1e-4);
        float atten = 1.0 / (1.0 + 0.09 * dist + 0.032 * dist * dist);
        vec3 pRad = uPointLightColor * (uPointLightIntensity * atten);
        Lo += evalCookTorrance(N, V, Lp, pRad, albedo, metallic, roughness, F0);
    }

    // 3. IBL hemisférico procedural (cielo cenit/horizonte + rebote de suelo + reflejo especular)
    float upFactor = clamp(N.y * 0.5 + 0.5, 0.0, 1.0);
    vec3 skyDiffuse = mix(uGroundColor, mix(uSkyHorizon, uSkyZenith, clamp(N.y, 0.0, 1.0)), upFactor);
    vec3 R = reflect(-V, N);
    float rUp = clamp(R.y, 0.0, 1.0);
    vec3 envSpec = (R.y >= 0.0)
        ? mix(uSkyHorizon, uSkyZenith, pow(rUp, 0.6))
        : mix(uSkyHorizon, uGroundColor, pow(clamp(-R.y, 0.0, 1.0), 0.5));

    vec3 F_ibl = fresnelSchlickRoughness(max(dot(N, V), 0.0), F0, roughness);
    vec3 kD_ibl = (1.0 - F_ibl) * (1.0 - metallic);
    vec3 ambient = (kD_ibl * skyDiffuse * albedo + F_ibl * envSpec * (1.0 - 0.65 * roughness)) * uAmbientStrength;

    vec3 color = ambient + Lo;
    // Tone mapping fílmico ACES + corrección gamma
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

        // Crear FBO de profundidad 2048x2048 para Shadow Mapping
        m_shadow_fbo = rlLoadFramebuffer();
        if (m_shadow_fbo == 0) return false;
        rlEnableFramebuffer(m_shadow_fbo);
        m_shadow_depth_tex = rlLoadTextureDepth(m_shadow_size, m_shadow_size, false);
        rlFramebufferAttach(m_shadow_fbo, m_shadow_depth_tex, RL_ATTACHMENT_DEPTH, RL_ATTACHMENT_TEXTURE2D, 0);
        rlDisableFramebuffer();

        // Cachear uniform locations
        m_loc_shadow_light_vp = GetShaderLocation(m_shadow_shader, "uLightVP");

        m_loc_pbr_light_vp = GetShaderLocation(m_pbr_shader, "uLightVP");
        m_loc_pbr_shadow_map = GetShaderLocation(m_pbr_shader, "uShadowMap");
        m_loc_pbr_use_albedo = GetShaderLocation(m_pbr_shader, "uUseAlbedoMap");
        m_loc_pbr_shadows_en = GetShaderLocation(m_pbr_shader, "uShadowsEnabled");
        m_loc_pbr_base_color = GetShaderLocation(m_pbr_shader, "uBaseColor");
        m_loc_pbr_metallic = GetShaderLocation(m_pbr_shader, "uMetallic");
        m_loc_pbr_roughness = GetShaderLocation(m_pbr_shader, "uRoughness");
        m_loc_pbr_light_dir = GetShaderLocation(m_pbr_shader, "uLightDir");
        m_loc_pbr_light_col = GetShaderLocation(m_pbr_shader, "uLightColor");
        m_loc_pbr_light_int = GetShaderLocation(m_pbr_shader, "uLightIntensity");
        m_loc_pbr_sky_zen = GetShaderLocation(m_pbr_shader, "uSkyZenith");
        m_loc_pbr_sky_hor = GetShaderLocation(m_pbr_shader, "uSkyHorizon");
        m_loc_pbr_ground = GetShaderLocation(m_pbr_shader, "uGroundColor");
        m_loc_pbr_amb_str = GetShaderLocation(m_pbr_shader, "uAmbientStrength");
        m_loc_pbr_pt_en = GetShaderLocation(m_pbr_shader, "uPointLightEnabled");
        m_loc_pbr_pt_pos = GetShaderLocation(m_pbr_shader, "uPointLightPos");
        m_loc_pbr_pt_col = GetShaderLocation(m_pbr_shader, "uPointLightColor");
        m_loc_pbr_pt_int = GetShaderLocation(m_pbr_shader, "uPointLightIntensity");
        m_loc_pbr_view_pos = GetShaderLocation(m_pbr_shader, "uViewPos");
        m_loc_pbr_shadow_bias = GetShaderLocation(m_pbr_shader, "uShadowBias");
        m_loc_pbr_exposure = GetShaderLocation(m_pbr_shader, "uExposure");

        // Primitivas compartidas para cajas rígidas y plano de suelo receptor de sombras
        m_box_mesh = GenMeshCube(1.0f, 1.0f, 1.0f);
        m_ground_mesh = GenMeshPlane(60.0f, 60.0f, 1, 1);

        Image white_img = GenImageColor(2, 2, WHITE);
        m_white_tex = LoadTextureFromImage(white_img);
        UnloadImage(white_img);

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
        UnloadTexture(m_white_tex);
        m_shadow_mat.shader = Shader{};
        m_pbr_mat.shader = Shader{};
        UnloadShader(m_shadow_shader);
        UnloadShader(m_pbr_shader);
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
        const VG_Vec3 light_pos = focus_center + ldir * 32.0f;
        const VG_Vec3 up = (std::abs(ldir.y) > 0.96f) ? VG_Vec3(0.0f, 0.0f, 1.0f) : VG_Vec3(0.0f, 1.0f, 0.0f);
        const VG_Mat4 light_view = glm::lookAt(light_pos, focus_center, up);
        const float ext = std::max(5.0f, cfg.m_shadow_extent_m);
        const VG_Mat4 light_proj = glm::ortho(-ext, ext, -ext, ext, 1.0f, 95.0f);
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
        const VG_Real slen = glm::length(env.m_sun_dir);
        const VG_Vec3 ldir = (slen > 1e-4f) ? (env.m_sun_dir / slen) : glm::normalize(VG_Vec3(0.45f, 0.78f, 0.42f));
        const float view_pos[3] = { camera.position.x, camera.position.y, camera.position.z };
        const float sun_col[3] = { 1.0f, 0.96f, 0.89f };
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
        SetShaderValue(m_pbr_shader, m_loc_pbr_pt_en, &pt_en, SHADER_UNIFORM_INT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_pt_pos, &cfg.m_point_light_pos.x, SHADER_UNIFORM_VEC3);
        SetShaderValue(m_pbr_shader, m_loc_pbr_pt_col, &cfg.m_point_light_rgb.x, SHADER_UNIFORM_VEC3);
        SetShaderValue(m_pbr_shader, m_loc_pbr_pt_int, &cfg.m_point_light_intensity, SHADER_UNIFORM_FLOAT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_view_pos, view_pos, SHADER_UNIFORM_VEC3);
        SetShaderValue(m_pbr_shader, m_loc_pbr_shadow_bias, &cfg.m_shadow_bias, SHADER_UNIFORM_FLOAT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_exposure, &cfg.m_exposure, SHADER_UNIFORM_FLOAT);

        // Vincular mapa de sombras en la unidad de textura 10
        const int shadow_slot = 10;
        rlActiveTextureSlot(shadow_slot);
        rlEnableTexture(m_shadow_depth_tex);
        SetShaderValue(m_pbr_shader, m_loc_pbr_shadow_map, &shadow_slot, SHADER_UNIFORM_INT);
        rlActiveTextureSlot(0);
    }

    void drawGroundPlane(VG_Real ground_y_m) {
        if (!m_initialized) return;
        const VG_Vec4 col(0.26f, 0.28f, 0.31f, 1.0f);
        const float metal = 0.04f;
        const float rough = 0.86f;
        const int use_map = 0;
        SetShaderValue(m_pbr_shader, m_loc_pbr_base_color, &col.x, SHADER_UNIFORM_VEC4);
        SetShaderValue(m_pbr_shader, m_loc_pbr_metallic, &metal, SHADER_UNIFORM_FLOAT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_roughness, &rough, SHADER_UNIFORM_FLOAT);
        SetShaderValue(m_pbr_shader, m_loc_pbr_use_albedo, &use_map, SHADER_UNIFORM_INT);
        m_pbr_mat.maps[MATERIAL_MAP_DIFFUSE].texture = m_white_tex;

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
                const float metal = is_static ? 0.15f : 0.35f;
                const float rough = is_static ? 0.68f : 0.38f;
                const int use_map = 0;
                SetShaderValue(m_pbr_shader, m_loc_pbr_base_color, &col.x, SHADER_UNIFORM_VEC4);
                SetShaderValue(m_pbr_shader, m_loc_pbr_metallic, &metal, SHADER_UNIFORM_FLOAT);
                SetShaderValue(m_pbr_shader, m_loc_pbr_roughness, &rough, SHADER_UNIFORM_FLOAT);
                SetShaderValue(m_pbr_shader, m_loc_pbr_use_albedo, &use_map, SHADER_UNIFORM_INT);
                m_pbr_mat.maps[MATERIAL_MAP_DIFFUSE].texture = m_white_tex;
                DrawMesh(m_box_mesh, m_pbr_mat, xf);
            }
        }
    }

    void drawAssetGpu(
        const VG_PbrAssetGpu& gpu,
        const VG_GlbAsset& asset,
        const VG_Vec3& world_offset,
        bool shadow_pass
    ) {
        if (!m_initialized) return;
        const Matrix xf = vg_glmToRaylibMatrix(glm::translate(VG_Mat4(1.0f), world_offset));
        for (const VG_PbrSubMeshGpu& sm : gpu.m_submeshes) {
            if (!sm.m_uploaded) continue;
            if (shadow_pass) {
                DrawMesh(sm.m_mesh, m_shadow_mat, xf);
            } else {
                VG_Vec4 col(0.72f, 0.74f, 0.78f, 1.0f);
                float metal = 0.05f;
                float rough = 0.55f;
                int use_map = 0;
                Texture2D albedo_tex = m_white_tex;
                if (sm.m_material_index >= 0 && static_cast<VG_Size>(sm.m_material_index) < asset.m_materials.size()) {
                    const VG_PbrMaterial& mat = asset.m_materials[static_cast<VG_Size>(sm.m_material_index)];
                    col = mat.m_base_color_factor;
                    metal = mat.m_metallic_factor;
                    rough = mat.m_roughness_factor;
                    if (mat.m_base_color_image >= 0 &&
                        static_cast<VG_Size>(mat.m_base_color_image) < gpu.m_textures.size() &&
                        gpu.m_textures[static_cast<VG_Size>(mat.m_base_color_image)].id != 0) {
                        albedo_tex = gpu.m_textures[static_cast<VG_Size>(mat.m_base_color_image)];
                        use_map = 1;
                    }
                }
                SetShaderValue(m_pbr_shader, m_loc_pbr_base_color, &col.x, SHADER_UNIFORM_VEC4);
                SetShaderValue(m_pbr_shader, m_loc_pbr_metallic, &metal, SHADER_UNIFORM_FLOAT);
                SetShaderValue(m_pbr_shader, m_loc_pbr_roughness, &rough, SHADER_UNIFORM_FLOAT);
                SetShaderValue(m_pbr_shader, m_loc_pbr_use_albedo, &use_map, SHADER_UNIFORM_INT);
                m_pbr_mat.maps[MATERIAL_MAP_DIFFUSE].texture = albedo_tex;
                DrawMesh(sm.m_mesh, m_pbr_mat, xf);
            }
        }
    }

private:
    bool m_initialized = false;
    int m_shadow_size = 2048;
    unsigned int m_shadow_fbo = 0;
    unsigned int m_shadow_depth_tex = 0;

    Shader m_shadow_shader{};
    Shader m_pbr_shader{};
    Material m_shadow_mat{};
    Material m_pbr_mat{};
    Mesh m_box_mesh{};
    Mesh m_ground_mesh{};
    Texture2D m_white_tex{};

    VG_Mat4 m_light_vp{1.0f};
    Matrix m_light_vp_rl{};

    int m_loc_shadow_light_vp = -1;
    int m_loc_pbr_light_vp = -1;
    int m_loc_pbr_shadow_map = -1;
    int m_loc_pbr_use_albedo = -1;
    int m_loc_pbr_shadows_en = -1;
    int m_loc_pbr_base_color = -1;
    int m_loc_pbr_metallic = -1;
    int m_loc_pbr_roughness = -1;
    int m_loc_pbr_light_dir = -1;
    int m_loc_pbr_light_col = -1;
    int m_loc_pbr_light_int = -1;
    int m_loc_pbr_sky_zen = -1;
    int m_loc_pbr_sky_hor = -1;
    int m_loc_pbr_ground = -1;
    int m_loc_pbr_amb_str = -1;
    int m_loc_pbr_pt_en = -1;
    int m_loc_pbr_pt_pos = -1;
    int m_loc_pbr_pt_col = -1;
    int m_loc_pbr_pt_int = -1;
    int m_loc_pbr_view_pos = -1;
    int m_loc_pbr_shadow_bias = -1;
    int m_loc_pbr_exposure = -1;
};

} // namespace vg
