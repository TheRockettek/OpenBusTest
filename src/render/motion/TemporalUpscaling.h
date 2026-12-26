#pragma once

#include "render/camera/CameraMath.h"

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace openbus::rendering {

enum class TemporalUpscalerProvider : std::uint8_t { Off, Fsr, Dlss };

// Quality presets shared by FSR 2 and DLSS; each maps to a per-axis render scale.
enum class TemporalUpscalerQuality : std::uint8_t {
    NativeAa,
    Quality,
    Balanced,
    Performance,
    UltraPerformance,
};

[[nodiscard]] TemporalUpscalerProvider parseTemporalUpscalerProvider(std::string_view value);
[[nodiscard]] std::string_view temporalUpscalerProviderName(TemporalUpscalerProvider provider);
[[nodiscard]] std::string_view temporalUpscalerProviderLabel(TemporalUpscalerProvider provider);
[[nodiscard]] TemporalUpscalerQuality parseTemporalUpscalerQuality(std::string_view value);
[[nodiscard]] std::string_view temporalUpscalerQualityName(TemporalUpscalerQuality quality);
[[nodiscard]] std::string_view temporalUpscalerQualityLabel(TemporalUpscalerQuality quality);
// Per-axis render/display ratio used by both providers' presets.
[[nodiscard]] double temporalUpscalerRenderScale(TemporalUpscalerQuality quality);

struct TemporalUpscalerAvailability {
    // Empty when the provider can run; otherwise a user-facing reason.
    std::optional<std::string> fsrUnavailableReason;
    std::optional<std::string> dlssUnavailableReason;
};

struct TemporalUpscalerResolution {
    TemporalUpscalerProvider requested = TemporalUpscalerProvider::Off;
    TemporalUpscalerProvider effective = TemporalUpscalerProvider::Off;
    // Explains why the effective provider differs from the requested one.
    std::string fallbackReason;
};

// Falls back from the requested provider to the other temporal upscaler, then to Off.
[[nodiscard]] TemporalUpscalerResolution
resolveTemporalUpscaler(TemporalUpscalerProvider requested,
                        const TemporalUpscalerAvailability& availability);

// Recommended jitter phase count for the upscale ratio (8 * ratio^2, at least 8).
[[nodiscard]] int temporalJitterPhaseCount(int renderWidth, int displayWidth);
// Halton(2,3) sub-pixel offset in render pixels within [-0.5, 0.5).
[[nodiscard]] std::array<double, 2> temporalJitterOffset(std::uint64_t frameIndex, int phaseCount);
// Offsets clip XY by the given render-pixel jitter (+X right, +Y down), scaled by clip W.
[[nodiscard]] Matrix4 applyProjectionJitter(const Matrix4& projection,
                                            const std::array<double, 2>& jitterPixels, int width,
                                            int height);

struct ReversedDepthPerspective {
    double nearPlane = 0.0;
    double farPlane = 0.0;
    double verticalFieldOfViewRadians = 0.0;
};

// Recovers camera parameters from a reversed-Z [0, 1] perspective projection.
[[nodiscard]] std::optional<ReversedDepthPerspective>
describeReversedDepthPerspective(const Matrix4& projection);

} // namespace openbus::rendering
