cmake_minimum_required(VERSION 3.20)
project(MotorVG VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Opciones de compilación y optimización SIMD (solo para targets propios del motor)
option(VG_ENABLE_AVX2 "Enable AVX2/FMA SIMD flags on x86/x64" ON)
set(VG_IS_X86 FALSE)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "AMD64|x86_64|X86|i[3-6]86")
    set(VG_IS_X86 TRUE)
endif()
if(MSVC)
    set(VG_COMPILE_OPTIONS /W4 /fp:precise)
    if(VG_ENABLE_AVX2 AND VG_IS_X86)
        list(APPEND VG_COMPILE_OPTIONS /arch:AVX2)
    endif()
else()
    set(VG_COMPILE_OPTIONS -Wall -Wextra -Wpedantic -fno-math-errno -fno-trapping-math)
    if(VG_ENABLE_AVX2 AND VG_IS_X86)
        list(APPEND VG_COMPILE_OPTIONS -mavx2 -mfma)
    endif()
endif()

# Dependencias externas (FetchContent)
include(FetchContent)

FetchContent_Declare(
    glm
    GIT_REPOSITORY https://github.com/g-truc/glm.git
    GIT_TAG 1.0.1
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(glm)

FetchContent_Declare(
    raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG 5.5
    GIT_SHALLOW TRUE
)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(raylib)

FetchContent_Declare(
    imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG docking
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(imgui)

FetchContent_Declare(
    rlimgui
    GIT_REPOSITORY https://github.com/raylib-extras/rlImGui.git
    GIT_TAG main
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(rlimgui)

FetchContent_Declare(
    imguizmo
    GIT_REPOSITORY https://github.com/CedricGuillemet/ImGuizmo.git
    GIT_TAG master
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(imguizmo)
if(TARGET imguizmo)
    set_target_properties(imguizmo PROPERTIES EXCLUDE_FROM_ALL TRUE)
endif()

add_library(vg_imgui_rl STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/imgui_demo.cpp
    ${rlimgui_SOURCE_DIR}/rlImGui.cpp
    ${imguizmo_SOURCE_DIR}/src/ImGuizmo.cpp
)
target_include_directories(vg_imgui_rl PUBLIC
    ${imgui_SOURCE_DIR}
    ${rlimgui_SOURCE_DIR}
    ${imguizmo_SOURCE_DIR}/src
)
target_link_libraries(vg_imgui_rl PUBLIC raylib)

# 1. Librería estática del núcleo físico (desacoplada del render)
add_library(vg_engine STATIC
    src/core/vg_core.cpp
    src/physics/vg_xpbd_solver.cpp
)

target_include_directories(vg_engine PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_options(vg_engine PRIVATE ${VG_COMPILE_OPTIONS})
target_link_libraries(vg_engine PUBLIC glm::glm)

# 2. Ejecutable Sandbox para pruebas y depuración visual
add_executable(vg_sandbox
    src/main.cpp
)

target_compile_options(vg_sandbox PRIVATE ${VG_COMPILE_OPTIONS})
target_link_libraries(vg_sandbox PRIVATE vg_engine raylib)

# 3. Editor visual estilo Unity (Raylib + Dear ImGui docking + rlImGui)
add_executable(vg_editor
    src/editor/vg_editor_main.cpp
)
target_include_directories(vg_editor PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_compile_options(vg_editor PRIVATE ${VG_COMPILE_OPTIONS})
target_link_libraries(vg_editor PRIVATE vg_engine raylib vg_imgui_rl)

# 4. Tests unitarios headless (sin Raylib ni ventana)
enable_testing()
add_executable(vg_unit_tests
    tests/vg_unit_tests.cpp
)
target_compile_options(vg_unit_tests PRIVATE ${VG_COMPILE_OPTIONS})
target_link_libraries(vg_unit_tests PRIVATE vg_engine)
add_test(NAME vg_unit_tests COMMAND vg_unit_tests WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})