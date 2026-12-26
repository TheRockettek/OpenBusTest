# Temporal upscaler SDKs: AMD FidelityFX Super Resolution 2 and NVIDIA DLSS (NGX).
# Both SDKs are pinned and hash-verified; configuration fails if either cannot be fetched.
include_guard(GLOBAL)

# ---------------------------------------------------------------------------------------------
# AMD FidelityFX Super Resolution 2.2.1 (MIT). Only the platform-independent core is compiled;
# OpenBus supplies its own Diligent backend and compiles the official GLSL passes at runtime.
set(OPENBUS_FSR2_COMMIT 1680d1edd5c034f88ebbbb793d8b88f8842cf804)
FetchContent_Declare(openbus_fsr2_src
    URL "https://github.com/GPUOpen-Effects/FidelityFX-FSR2/archive/${OPENBUS_FSR2_COMMIT}.tar.gz"
    URL_HASH SHA256=19df8378ea882d437a6d61eeaa1c50b7e091fe409dd3029be8f0d819c7a89d75
)
FetchContent_GetProperties(openbus_fsr2_src)
if(NOT openbus_fsr2_src_POPULATED)
    cmake_policy(PUSH)
    if(POLICY CMP0169)
        cmake_policy(SET CMP0169 OLD)
    endif()
    FetchContent_Populate(openbus_fsr2_src)
    cmake_policy(POP)
endif()

set(OPENBUS_FSR2_API_DIR "${openbus_fsr2_src_SOURCE_DIR}/src/ffx-fsr2-api")
add_library(openbus_fsr2_core STATIC
    "${OPENBUS_FSR2_API_DIR}/ffx_fsr2.cpp"
    "${OPENBUS_FSR2_API_DIR}/ffx_assert.cpp"
)
target_include_directories(openbus_fsr2_core SYSTEM PUBLIC "${OPENBUS_FSR2_API_DIR}")
# FFX_GCC keeps FFX_API empty so the static core does not export symbols on Windows.
target_compile_definitions(openbus_fsr2_core PUBLIC FFX_GCC=1)
if(MSVC)
    target_compile_options(openbus_fsr2_core PRIVATE /W0)
else()
    target_compile_options(openbus_fsr2_core PRIVATE -w
        -include "${PROJECT_SOURCE_DIR}/cmake/fsr2/OpenBusFsr2Compat.h")
endif()
set_target_properties(openbus_fsr2_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Embed the GLSL passes and their headers so the runtime backend needs no shader files on disk.
set(OPENBUS_FSR2_SHADER_DIR "${OPENBUS_FSR2_API_DIR}/shaders")
set(OPENBUS_FSR2_EMBEDDED "${CMAKE_BINARY_DIR}/generated/OpenBusFsr2Shaders.cpp")
set(OPENBUS_FSR2_EMBEDDED_STAMP "${CMAKE_BINARY_DIR}/generated/OpenBusFsr2Shaders.stamp")
set(OPENBUS_FSR2_EMBED_VERSION "${OPENBUS_FSR2_COMMIT};1")
set(OPENBUS_FSR2_EXISTING_STAMP "")
if(EXISTS "${OPENBUS_FSR2_EMBEDDED_STAMP}")
    file(READ "${OPENBUS_FSR2_EMBEDDED_STAMP}" OPENBUS_FSR2_EXISTING_STAMP)
endif()
if(NOT EXISTS "${OPENBUS_FSR2_EMBEDDED}" OR
   NOT OPENBUS_FSR2_EXISTING_STAMP STREQUAL OPENBUS_FSR2_EMBED_VERSION)
    file(GLOB OPENBUS_FSR2_SHADER_FILES RELATIVE "${OPENBUS_FSR2_SHADER_DIR}"
        "${OPENBUS_FSR2_SHADER_DIR}/*.h" "${OPENBUS_FSR2_SHADER_DIR}/*.glsl")
    list(FILTER OPENBUS_FSR2_SHADER_FILES EXCLUDE REGEX "hlsl|_cpu\\.h$")
    list(SORT OPENBUS_FSR2_SHADER_FILES)
    set(embeddedArrays "")
    set(embeddedTable "")
    set(fileIndex 0)
    foreach(shaderFile IN LISTS OPENBUS_FSR2_SHADER_FILES)
        file(READ "${OPENBUS_FSR2_SHADER_DIR}/${shaderFile}" shaderHex HEX)
        string(LENGTH "${shaderHex}" hexLength)
        math(EXPR byteCount "${hexLength} / 2")
        string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," shaderBytes "${shaderHex}")
        string(REGEX REPLACE "((0x[0-9a-f][0-9a-f],){32})" "\\1\n" shaderBytes "${shaderBytes}")
        string(APPEND embeddedArrays
            "constexpr unsigned char file${fileIndex}[] = {\n${shaderBytes}\n};\n")
        string(APPEND embeddedTable
            "    {\"${shaderFile}\", file${fileIndex}, ${byteCount}},\n")
        math(EXPR fileIndex "${fileIndex} + 1")
    endforeach()
    file(WRITE "${OPENBUS_FSR2_EMBEDDED}"
        "// Generated from FidelityFX-FSR2 ${OPENBUS_FSR2_COMMIT}; do not edit.\n"
        "#include \"render/diligent/DiligentFsr2Shaders.h\"\n\n"
        "namespace openbus::rendering {\nnamespace {\n${embeddedArrays}"
        "constexpr Fsr2EmbeddedShaderFile files[] = {\n${embeddedTable}};\n"
        "} // namespace\n\n"
        "std::span<const Fsr2EmbeddedShaderFile> fsr2EmbeddedShaderFiles() noexcept {\n"
        "    return files;\n}\n\n} // namespace openbus::rendering\n")
    file(WRITE "${OPENBUS_FSR2_EMBEDDED_STAMP}" "${OPENBUS_FSR2_EMBED_VERSION}")
endif()

# ---------------------------------------------------------------------------------------------
# NVIDIA DLSS Super Resolution SDK 310.9.16 (NVIDIA RTX SDK license, see LICENSE.txt).
set(OPENBUS_DLSS_VERSION 310.9.16)
set(OPENBUS_DLSS_URL_BASE "https://raw.githubusercontent.com/NVIDIA/DLSS/v${OPENBUS_DLSS_VERSION}"
    CACHE STRING "Base URL (or file:// mirror) for the pinned NVIDIA DLSS SDK files")
set(OPENBUS_DLSS_ROOT "${CMAKE_BINARY_DIR}/_deps/nvidia_dlss-${OPENBUS_DLSS_VERSION}")

set(OPENBUS_DLSS_FILES
    "LICENSE.txt|d4216e39ebef5f9b50a6712ebb37beeb5379862a67733a9999c651f21592aaf0"
    "include/nvsdk_ngx.h|dc38e7467cf415379c9d12ae1b6e4a494c453ed92720fb53e92aecb523e7b848"
    "include/nvsdk_ngx_defs.h|ea23f33497cd274860d1c25a97644fce807dcb0037c594547203343103fad03e"
    "include/nvsdk_ngx_defs_vk.h|0a24d0861ace7d6b9362a67b7f08bea1b33ea123c5ce730b19133de8a891d031"
    "include/nvsdk_ngx_helpers_vk.h|c192bff72138f12f770db48e12c1d8f712dfc81ea0e8e055ebb27d8dd1b31623"
    "include/nvsdk_ngx_params.h|943bc8cc5cdae03b6303016fbad3183636f2335ae27a2d18776798c3b4efabbc"
    "include/nvsdk_ngx_vk.h|2d364ce7132881eb669e9498fd570d74cba563b1fbebc82c235f8e1ad2dd8b6d"
    "include/nvsdk_ngx_loader.h|abdf5f66a692620538357d29fdf78e3e2a677ee8140b7a638962ecb766585e75"
)
string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" OPENBUS_DLSS_PROCESSOR)
set(OPENBUS_DLSS_SUPPORTED_PLATFORM OFF)
if(CMAKE_SIZEOF_VOID_P EQUAL 8 AND OPENBUS_DLSS_PROCESSOR MATCHES "^(x86_64|amd64|x64)$")
    if(WIN32 AND MSVC)
        set(OPENBUS_DLSS_SUPPORTED_PLATFORM ON)
        set(OPENBUS_DLSS_LINK_LIBRARY "lib/Windows_x86_64/x64/nvsdk_ngx_d.lib")
        set(OPENBUS_DLSS_RUNTIME "lib/Windows_x86_64/rel/nvngx_dlss.dll")
        list(APPEND OPENBUS_DLSS_FILES
            "${OPENBUS_DLSS_LINK_LIBRARY}|bc43df9ec032004fde681d3e3afd01cde239e03a0125b822e88674c84287f99c"
            "${OPENBUS_DLSS_RUNTIME}|d00b5b0ab29c3ca101b70c3a5ecb3a01b7ef33766a3383a28a18623083e6123e")
    elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        set(OPENBUS_DLSS_SUPPORTED_PLATFORM ON)
        set(OPENBUS_DLSS_LINK_LIBRARY "lib/Linux_x86_64/libnvsdk_ngx.a")
        set(OPENBUS_DLSS_RUNTIME
            "lib/Linux_x86_64/rel/libnvidia-ngx-dlss.so.${OPENBUS_DLSS_VERSION}")
        list(APPEND OPENBUS_DLSS_FILES
            "${OPENBUS_DLSS_LINK_LIBRARY}|d3c50bb0d9624fc35e502a8e929b8fc1e2b505017ebdb84c0d5b627e11a235df"
            "${OPENBUS_DLSS_RUNTIME}|30982c937afed85c96b8d313323de9a650a2eec6de1bb0f714b21750f4ce98f6")
    endif()
endif()

add_library(openbus_nvidia_ngx INTERFACE)
if(OPENBUS_DLSS_SUPPORTED_PLATFORM)
    foreach(entry IN LISTS OPENBUS_DLSS_FILES)
        string(REPLACE "|" ";" entryParts "${entry}")
        list(GET entryParts 0 relativePath)
        list(GET entryParts 1 expectedHash)
        set(destination "${OPENBUS_DLSS_ROOT}/${relativePath}")
        if(EXISTS "${destination}")
            file(SHA256 "${destination}" existingHash)
            if(existingHash STREQUAL expectedHash)
                continue()
            endif()
        endif()
        message(STATUS "Downloading NVIDIA DLSS SDK file ${relativePath}")
        file(DOWNLOAD "${OPENBUS_DLSS_URL_BASE}/${relativePath}" "${destination}"
            EXPECTED_HASH SHA256=${expectedHash}
            TLS_VERIFY ON
            STATUS downloadStatus)
        list(GET downloadStatus 0 downloadCode)
        if(NOT downloadCode EQUAL 0)
            file(REMOVE "${destination}")
            list(GET downloadStatus 1 downloadMessage)
            message(FATAL_ERROR
                "Failed to download NVIDIA DLSS SDK file ${relativePath}: ${downloadMessage}. "
                "Set OPENBUS_DLSS_URL_BASE to a mirror containing the v${OPENBUS_DLSS_VERSION} "
                "SDK layout.")
        endif()
    endforeach()
    target_include_directories(openbus_nvidia_ngx SYSTEM INTERFACE "${OPENBUS_DLSS_ROOT}/include")
    target_link_libraries(openbus_nvidia_ngx INTERFACE
        "${OPENBUS_DLSS_ROOT}/${OPENBUS_DLSS_LINK_LIBRARY}" ${CMAKE_DL_LIBS})
    target_compile_definitions(openbus_nvidia_ngx INTERFACE OPENBUS_HAS_DLSS=1)
    set(OPENBUS_DLSS_RUNTIME_PATH "${OPENBUS_DLSS_ROOT}/${OPENBUS_DLSS_RUNTIME}")
else()
    message(STATUS "NVIDIA DLSS is unavailable for ${CMAKE_SYSTEM_NAME}/${CMAKE_SYSTEM_PROCESSOR}; "
        "OpenBus will offer FidelityFX Super Resolution only")
    set(OPENBUS_DLSS_RUNTIME_PATH "")
endif()

# Copies the DLSS runtime next to an executable, where the NGX loader is pointed to search.
function(openbus_copy_dlss_runtime target)
    if(OPENBUS_DLSS_RUNTIME_PATH)
        add_custom_command(TARGET ${target} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different "${OPENBUS_DLSS_RUNTIME_PATH}"
                "$<TARGET_FILE_DIR:${target}>"
            COMMAND ${CMAKE_COMMAND} -E copy_if_different "${OPENBUS_DLSS_ROOT}/LICENSE.txt"
                "$<TARGET_FILE_DIR:${target}>/NVIDIA_DLSS_LICENSE.txt"
            VERBATIM)
    endif()
endfunction()
