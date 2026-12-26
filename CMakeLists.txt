cmake_minimum_required(VERSION 3.21)

project(OpenBus VERSION 0.1.0 LANGUAGES CXX)

if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
endif()
if(POLICY CMP0177)
    cmake_policy(SET CMP0177 NEW)
    set(CMAKE_POLICY_DEFAULT_CMP0177 NEW)
endif()

enable_testing()

set(OPENBUS_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD ${OPENBUS_CXX_STANDARD})
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)

if(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
    message(FATAL_ERROR
        "OpenBus requires an exact C++23 compiler mode. Native MSVC has no "
        "/std:c++23 switch and CMake maps C++23 to /std:c++latest. Configure "
        "with Clang-cl 17+ or another compiler that exposes an exact C++23 mode.")
endif()

if(NOT DEFINED CMAKE_CXX23_STANDARD_COMPILE_OPTION OR
   CMAKE_CXX23_STANDARD_COMPILE_OPTION STREQUAL "" OR
   CMAKE_CXX23_STANDARD_COMPILE_OPTION MATCHES "latest|2b")
    message(FATAL_ERROR
        "OpenBus requires CMake to provide an exact C++23 compiler option; "
        "the selected compiler does not meet that requirement.")
endif()

option(OPENBUS_ENABLE_CLANG_TIDY
       "Run clang-tidy during compilation"
       OFF)

option(OPENBUS_ENABLE_IPO
    "Enable interprocedural/link-time optimization for Release builds"
    ON)

option(OPENBUS_ENABLE_PERF_TRACE
       "Compile performance tracing instrumentation"
       OFF)

option(OPENBUS_BUILD_VULKAN_PROBE
    "Build an opt-in Vulkan swapchain smoke probe"
    OFF)

option(OPENBUS_BUILD_DILIGENT_VULKAN_PROBE
    "Build an opt-in Diligent Engine Vulkan interop probe"
    OFF)

option(OPENBUS_BUILD_DILIGENT_RENDERER
    "Build the production Diligent Vulkan renderer"
    ON)

if(NOT OPENBUS_BUILD_DILIGENT_RENDERER)
    message(FATAL_ERROR "The OpenBus production executable requires the Diligent renderer.")
endif()

if((OPENBUS_BUILD_DILIGENT_VULKAN_PROBE OR OPENBUS_BUILD_DILIGENT_RENDERER) AND
   NOT CMAKE_C_COMPILER AND
   CMAKE_CXX_COMPILER_ID STREQUAL "Clang" AND
   CMAKE_CXX_COMPILER_FRONTEND_VARIANT STREQUAL "MSVC")
    set(CMAKE_C_COMPILER "${CMAKE_CXX_COMPILER}" CACHE FILEPATH
        "C compiler used by DiligentCore")
endif()

if(OPENBUS_ENABLE_PERF_TRACE)
    set(OPENBUS_PERF_TRACE_DEFINE 1)
else()
    set(OPENBUS_PERF_TRACE_DEFINE 0)
endif()

if(OPENBUS_ENABLE_CLANG_TIDY)
    find_program(OPENBUS_CLANG_TIDY_EXECUTABLE NAMES clang-tidy REQUIRED)
    set(CMAKE_CXX_CLANG_TIDY "${OPENBUS_CLANG_TIDY_EXECUTABLE}")
endif()

include(FetchContent)

FetchContent_Declare(openbus_cpp_httplib_src
    GIT_REPOSITORY https://github.com/yhirose/cpp-httplib.git
    GIT_TAG v0.18.6
)
FetchContent_GetProperties(openbus_cpp_httplib_src)
if(NOT openbus_cpp_httplib_src_POPULATED)
    cmake_policy(PUSH)
    if(POLICY CMP0169)
        cmake_policy(SET CMP0169 OLD)
    endif()
    FetchContent_Populate(openbus_cpp_httplib_src)
    cmake_policy(POP)
endif()

FetchContent_Declare(openbus_nlohmann_json_src
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG v3.11.3
)
FetchContent_GetProperties(openbus_nlohmann_json_src)
if(NOT openbus_nlohmann_json_src_POPULATED)
    cmake_policy(PUSH)
    if(POLICY CMP0169)
        cmake_policy(SET CMP0169 OLD)
    endif()
    FetchContent_Populate(openbus_nlohmann_json_src)
    cmake_policy(POP)
endif()

add_library(openbus_http_headers INTERFACE)
target_include_directories(openbus_http_headers SYSTEM INTERFACE
    "${openbus_cpp_httplib_src_SOURCE_DIR}")
add_library(openbus_json_headers INTERFACE)
target_include_directories(openbus_json_headers SYSTEM INTERFACE
    "${openbus_nlohmann_json_src_SOURCE_DIR}/single_include")

find_package(ODE CONFIG QUIET)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    find_package(glfw3 3.4 CONFIG QUIET)
else()
    find_package(glfw3 CONFIG QUIET)
endif()
find_package(OpenAL CONFIG REQUIRED)

if(TARGET glfw3::glfw AND NOT TARGET glfw)
    add_library(OpenBus::GLFW ALIAS glfw3::glfw)
elseif(TARGET glfw AND NOT TARGET OpenBus::GLFW)
    add_library(OpenBus::GLFW ALIAS glfw)
endif()

if(NOT TARGET OpenBus::GLFW)
    message(STATUS
        "glfw3 was not found via CMake package config; fetching GLFW from GitHub.")
    FetchContent_Declare(glfw
        GIT_REPOSITORY https://github.com/glfw/glfw.git
        GIT_TAG 3.4
    )
    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(glfw)
    add_library(OpenBus::GLFW ALIAS glfw)
endif()

if(OPENBUS_BUILD_VULKAN_PROBE)
    FetchContent_Declare(openbus_vulkan_headers
        GIT_REPOSITORY https://github.com/KhronosGroup/Vulkan-Headers.git
        GIT_TAG vulkan-sdk-1.4.357.0
    )
    FetchContent_GetProperties(openbus_vulkan_headers)
    if(NOT openbus_vulkan_headers_POPULATED)
        cmake_policy(PUSH)
        if(POLICY CMP0169)
            cmake_policy(SET CMP0169 OLD)
        endif()
        FetchContent_Populate(openbus_vulkan_headers)
        cmake_policy(POP)
    endif()

    FetchContent_Declare(openbus_volk
        GIT_REPOSITORY https://github.com/zeux/volk.git
        GIT_TAG vulkan-sdk-1.4.357.0
    )
    FetchContent_GetProperties(openbus_volk)
    if(NOT openbus_volk_POPULATED)
        cmake_policy(PUSH)
        if(POLICY CMP0169)
            cmake_policy(SET CMP0169 OLD)
        endif()
        FetchContent_Populate(openbus_volk)
        cmake_policy(POP)
    endif()
endif()

if(OPENBUS_BUILD_DILIGENT_VULKAN_PROBE OR OPENBUS_BUILD_DILIGENT_RENDERER)
    if(NOT WIN32 AND NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
        message(FATAL_ERROR
            "The Diligent Vulkan build supports Windows and Linux (X11) only.")
    endif()

    set(DILIGENT_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(DILIGENT_NO_DIRECT3D11 ON CACHE BOOL "" FORCE)
    set(DILIGENT_NO_DIRECT3D12 ON CACHE BOOL "" FORCE)
    set(DILIGENT_NO_OPENGL ON CACHE BOOL "" FORCE)
    set(DILIGENT_NO_VULKAN OFF CACHE BOOL "" FORCE)
    set(DILIGENT_NO_WEBGPU ON CACHE BOOL "" FORCE)
    set(DILIGENT_NO_ARCHIVER ON CACHE BOOL "" FORCE)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        set(DILIGENT_MSVC_RELEASE_COMPILE_OPTIONS "" CACHE STRING
            "MSVC release options are not valid for Clang-cl" FORCE)
    endif()

    FetchContent_Declare(diligentcore
        GIT_REPOSITORY https://github.com/DiligentGraphics/DiligentCore.git
        GIT_TAG v2.5.6
        GIT_SHALLOW TRUE
        GIT_SUBMODULES_RECURSE TRUE
    )
    set(OPENBUS_PREVIOUS_POLICY_VERSION_MINIMUM "${CMAKE_POLICY_VERSION_MINIMUM}")
    set(CMAKE_POLICY_VERSION_MINIMUM 3.10)
    FetchContent_MakeAvailable(diligentcore)
    set(CMAKE_POLICY_VERSION_MINIMUM "${OPENBUS_PREVIOUS_POLICY_VERSION_MINIMUM}")
    unset(OPENBUS_PREVIOUS_POLICY_VERSION_MINIMUM)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND
       CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang" AND
       TARGET SPIRV)
        target_compile_options(SPIRV PRIVATE -include cstdint)
    endif()
    if(TARGET Diligent-GraphicsEngineVk-shared)
        set_property(TARGET Diligent-GraphicsEngineVk-shared PROPERTY EXCLUDE_FROM_ALL TRUE)
    endif()
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        if(TARGET Diligent-BuildSettings)
            get_target_property(diligentBuildOptions Diligent-BuildSettings
                INTERFACE_COMPILE_OPTIONS)
            if(diligentBuildOptions)
                list(FILTER diligentBuildOptions EXCLUDE REGEX "^/W4$|^/MP$")
                if(CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL "23")
                    # Diligent 2.5.6's Clang warning set floods newer Clang builds.
                    list(FILTER diligentBuildOptions EXCLUDE REGEX "^-W")
                endif()
                set_property(TARGET Diligent-BuildSettings PROPERTY
                    INTERFACE_COMPILE_OPTIONS "${diligentBuildOptions}")
            endif()
            target_compile_options(Diligent-BuildSettings INTERFACE
                -Wno-c++98-compat
                -Wno-c++98-compat-pedantic
                -Wno-padded)
        endif()
    endif()
    include("${PROJECT_SOURCE_DIR}/cmake/OpenBusUpscalers.cmake")
endif()

FetchContent_Declare(gli
    GIT_REPOSITORY https://github.com/g-truc/gli.git
    GIT_TAG 0.8.2.0
)
FetchContent_GetProperties(gli)
if(NOT gli_POPULATED)
    cmake_policy(PUSH)
    if(POLICY CMP0169)
        cmake_policy(SET CMP0169 OLD)
    endif()
    FetchContent_Populate(gli)
    cmake_policy(POP)
endif()

FetchContent_Declare(stb
    GIT_REPOSITORY https://github.com/nothings/stb.git
    GIT_TAG 003501f6d7a8668ce8b6d875e34dd97ad0d5d5b5
)
FetchContent_GetProperties(stb)
if(NOT stb_POPULATED)
    cmake_policy(PUSH)
    if(POLICY CMP0169)
        cmake_policy(SET CMP0169 OLD)
    endif()
    FetchContent_Populate(stb)
    cmake_policy(POP)
endif()

FetchContent_Declare(imgui
    URL https://github.com/ocornut/imgui/archive/refs/tags/v1.91.9b.tar.gz
)
FetchContent_GetProperties(imgui)
if(NOT imgui_POPULATED)
    cmake_policy(PUSH)
    if(POLICY CMP0169)
        cmake_policy(SET CMP0169 OLD)
    endif()
    FetchContent_Populate(imgui)
    cmake_policy(POP)
endif()

# Roboto Medium (Apache License 2.0, shipped in imgui/misc/fonts) is embedded so the interface
# scale can rasterize sharp glyphs at any size instead of stretching the 13 px bitmap font.
set(OPENBUS_IMGUI_FONT_SOURCE "${imgui_SOURCE_DIR}/misc/fonts/Roboto-Medium.ttf")
set(OPENBUS_IMGUI_FONT_EMBEDDED "${CMAKE_BINARY_DIR}/generated/OpenBusImGuiFont.cpp")
if(NOT EXISTS "${OPENBUS_IMGUI_FONT_EMBEDDED}" OR
   "${OPENBUS_IMGUI_FONT_SOURCE}" IS_NEWER_THAN "${OPENBUS_IMGUI_FONT_EMBEDDED}")
    file(READ "${OPENBUS_IMGUI_FONT_SOURCE}" fontHex HEX)
    string(LENGTH "${fontHex}" fontHexLength)
    math(EXPR fontByteCount "${fontHexLength} / 2")
    string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," fontBytes "${fontHex}")
    string(REGEX REPLACE "((0x[0-9a-f][0-9a-f],){32})" "\\1\n" fontBytes "${fontBytes}")
    file(WRITE "${OPENBUS_IMGUI_FONT_EMBEDDED}"
        "// Generated from imgui/misc/fonts/Roboto-Medium.ttf; do not edit.\n"
        "#include <cstddef>\n\nnamespace openbus::ui {\nnamespace {\n"
        "alignas(4) constexpr unsigned char robotoMedium[] = {\n${fontBytes}\n};\n"
        "} // namespace\n\n"
        "const unsigned char* embeddedUiFontData() noexcept {\n    return robotoMedium;\n}\n\n"
        "std::size_t embeddedUiFontSize() noexcept {\n    return ${fontByteCount};\n}\n\n"
        "} // namespace openbus::ui\n")
    unset(fontHex)
    unset(fontBytes)
endif()

add_library(openbus_imgui_core STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${OPENBUS_IMGUI_FONT_EMBEDDED}
)
target_include_directories(openbus_imgui_core PUBLIC
    ${imgui_SOURCE_DIR}
    ${imgui_SOURCE_DIR}/backends
)
target_compile_definitions(openbus_imgui_core PRIVATE GLFW_INCLUDE_NONE)
target_link_libraries(openbus_imgui_core PUBLIC OpenBus::GLFW)

if(NOT TARGET glfw)
    message(FATAL_ERROR
        "GLFW was not found and could not be fetched automatically. "
        "Install glfw3 with a package manager such as vcpkg, or set glfw3_DIR "
        "or CMAKE_PREFIX_PATH to a GLFW installation.")
endif()

find_package(ZLIB REQUIRED)
find_package(TIFF REQUIRED)

if(TARGET ODE::ODE)
    set(OPENBUS_ODE_TARGET ODE::ODE)
else()
    find_path(ODE_INCLUDE_DIR NAMES ode/ode.h)
    find_library(ODE_LIBRARY NAMES ode ode_double ode_single)

    if(NOT ODE_INCLUDE_DIR OR NOT ODE_LIBRARY)
        message(FATAL_ERROR
            "ODE was not found. Install the ODE development package or set "
            "CMAKE_PREFIX_PATH to an ODE installation.")
    endif()

    add_library(OpenBus::ODE UNKNOWN IMPORTED)
    set_target_properties(OpenBus::ODE PROPERTIES
        IMPORTED_LOCATION "${ODE_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${ODE_INCLUDE_DIR}")
    set(OPENBUS_ODE_TARGET OpenBus::ODE)
endif()

find_package(Threads REQUIRED)

# Keep every executable beside the copied runtime DLLs so the game, probes and
# helper scripts can all be run straight from the build directory.
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")

# Module includes are rooted here, e.g. #include "core/Logger.h".
set(OPENBUS_SOURCE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/src")

# Header-only third-party code used by the asset and render modules.
add_library(openbus_third_party_headers INTERFACE)
target_include_directories(openbus_third_party_headers SYSTEM INTERFACE
    ${gli_SOURCE_DIR}
    ${gli_SOURCE_DIR}/external/glm
    ${stb_SOURCE_DIR})

# Vendored Lua 5.1 (LuaJIT-compatible) headers and Windows import library.
set(OPENBUS_LUA_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/third_party/lua51")
if(WIN32)
    add_library(OpenBusLua SHARED IMPORTED)
    set_target_properties(OpenBusLua PROPERTIES
        IMPORTED_IMPLIB "${OPENBUS_LUA_ROOT}/lib/lua51.lib"
        IMPORTED_LOCATION "${OPENBUS_LUA_ROOT}/lib/lua51.dll"
        INTERFACE_INCLUDE_DIRECTORIES "${OPENBUS_LUA_ROOT}/include")
else()
    find_library(OPENBUS_LUA_LIBRARY NAMES lua5.1 lua51 REQUIRED)
    add_library(OpenBusLua INTERFACE)
    target_link_libraries(OpenBusLua INTERFACE ${OPENBUS_LUA_LIBRARY})
    target_include_directories(OpenBusLua SYSTEM INTERFACE "${OPENBUS_LUA_ROOT}/include")
endif()

function(openbus_copy_lua_runtime target)
    if(WIN32)
        add_custom_command(TARGET ${target} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${OPENBUS_LUA_ROOT}/lib/lua51.dll"
                "$<TARGET_FILE_DIR:${target}>/lua51.dll")
    endif()
endfunction()

if(OPENBUS_ENABLE_IPO)
    include(CheckIPOSupported)
    check_ipo_supported(RESULT OPENBUS_IPO_SUPPORTED OUTPUT OPENBUS_IPO_ERROR LANGUAGES CXX)
    if(NOT OPENBUS_IPO_SUPPORTED)
        message(WARNING "IPO/LTO is unavailable; continuing without it: ${OPENBUS_IPO_ERROR}")
    endif()
endif()

# Warning level, platform defines and optimisation settings shared by all
# first-party targets (module libraries and the game executable).
function(openbus_apply_project_settings target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /permissive-
            $<$<CONFIG:Release>:/Gy>
            $<$<CONFIG:Release>:/Gw>
            $<$<CONFIG:Release>:/Zi>
            $<$<CONFIG:RelWithDebInfo>:/Gy>
            $<$<CONFIG:RelWithDebInfo>:/Gw>)
        target_compile_definitions(${target} PRIVATE _CRT_SECURE_NO_WARNINGS GLFW_INCLUDE_NONE)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    if(OPENBUS_IPO_SUPPORTED)
        set_property(TARGET ${target} PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
        set_property(TARGET ${target} PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELWITHDEBINFO TRUE)
    endif()
endfunction()

add_subdirectory(src)
add_subdirectory(tests EXCLUDE_FROM_ALL)
add_subdirectory(tools)