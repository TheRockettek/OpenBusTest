#pragma once

#include <cstddef>
#include <string_view>

namespace openbus::app {

enum class BenchmarkGpuPass : std::size_t {
    Reflections,
    MainOpaque,
    MainTransparent,
    Composition,
    Count,
};

inline constexpr std::size_t benchmarkGpuPassCount =
    static_cast<std::size_t>(BenchmarkGpuPass::Count);

struct BenchmarkGpuPassTimingCounts {
    std::size_t attempted = 0;
    std::size_t dropped = 0;
    std::size_t pending = 0;
};

constexpr std::string_view benchmarkGpuPassName(BenchmarkGpuPass pass) noexcept {
    switch (pass) {
    case BenchmarkGpuPass::Reflections:
        return "reflections";
    case BenchmarkGpuPass::MainOpaque:
        return "main_opaque";
    case BenchmarkGpuPass::MainTransparent:
        return "main_transparent";
    case BenchmarkGpuPass::Composition:
        return "composition";
    case BenchmarkGpuPass::Count:
        return "invalid";
    }
    return "invalid";
}

} // namespace openbus::app
