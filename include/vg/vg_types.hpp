#pragma once

#include <cstddef>
#include <cstdint>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

namespace vg {

// Tipos de tamaño fijo
using VG_Index = uint32_t;
using VG_SignedIndex = int32_t;
using VG_Size = size_t;
using VG_Real = float;

// Alias matemáticos (GLM)
using VG_Vec2 = glm::vec2;
using VG_Vec3 = glm::vec3;
using VG_Vec4 = glm::vec4;
using VG_UVec4 = glm::uvec4;
using VG_Quat = glm::quat;
using VG_Mat4 = glm::mat4;

// Constantes por defecto del motor
constexpr VG_Real VG_DEFAULT_FIXED_DT_SEC = 1.0f / 60.0f;
constexpr VG_Index VG_DEFAULT_SUBSTEPS = 8;

} // namespace vg
