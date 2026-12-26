#pragma once

#include <cstddef>
#include <span>

namespace openbus::rendering {

struct Fsr2EmbeddedShaderFile {
    const char* name;
    const unsigned char* data;
    std::size_t size;
};

// FidelityFX FSR 2 GLSL passes and headers, embedded at configure time.
std::span<const Fsr2EmbeddedShaderFile> fsr2EmbeddedShaderFiles() noexcept;

} // namespace openbus::rendering
