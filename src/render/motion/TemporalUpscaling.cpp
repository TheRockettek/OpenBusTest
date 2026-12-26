#include "render/motion/TemporalUpscaling.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace openbus::rendering {
namespace {

double halton(std::uint64_t index, std::uint64_t base) {
    double fraction = 1.0;
    double result = 0.0;
    while (index > 0) {
        fraction /= static_cast<double>(base);
        result += fraction * static_cast<double>(index % base);
        index /= base;
    }
    return result;
}

std::string unavailableMessage(TemporalUpscalerProvider provider,
                               const std::optional<std::string>& reason) {
    std::string message(temporalUpscalerProviderLabel(provider));
    message += " unavailable";
    if (reason.has_value() && !reason->empty()) {
        message += ": ";
        message += *reason;
    }
    return message;
}

} // namespace

TemporalUpscalerProvider parseTemporalUpscalerProvider(std::string_view value) {
    if (value == "off")
        return TemporalUpscalerProvider::Off;
    if (value == "fsr")
        return TemporalUpscalerProvider::Fsr;
    if (value == "dlss")
        return TemporalUpscalerProvider::Dlss;
    throw std::invalid_argument("upscaler must be off, fsr or dlss");
}

std::string_view temporalUpscalerProviderName(TemporalUpscalerProvider provider) {
    switch (provider) {
    case TemporalUpscalerProvider::Off:
        return "off";
    case TemporalUpscalerProvider::Fsr:
        return "fsr";
    case TemporalUpscalerProvider::Dlss:
        return "dlss";
    }
    throw std::invalid_argument("Unknown temporal upscaler provider");
}

std::string_view temporalUpscalerProviderLabel(TemporalUpscalerProvider provider) {
    switch (provider) {
    case TemporalUpscalerProvider::Off:
        return "Off";
    case TemporalUpscalerProvider::Fsr:
        return "AMD FidelityFX Super Resolution 2";
    case TemporalUpscalerProvider::Dlss:
        return "NVIDIA DLSS Super Resolution";
    }
    throw std::invalid_argument("Unknown temporal upscaler provider");
}

TemporalUpscalerQuality parseTemporalUpscalerQuality(std::string_view value) {
    if (value == "native_aa")
        return TemporalUpscalerQuality::NativeAa;
    if (value == "quality")
        return TemporalUpscalerQuality::Quality;
    if (value == "balanced")
        return TemporalUpscalerQuality::Balanced;
    if (value == "performance")
        return TemporalUpscalerQuality::Performance;
    if (value == "ultra_performance")
        return TemporalUpscalerQuality::UltraPerformance;
    throw std::invalid_argument(
        "upscaler quality must be native_aa, quality, balanced, performance or ultra_performance");
}

std::string_view temporalUpscalerQualityName(TemporalUpscalerQuality quality) {
    switch (quality) {
    case TemporalUpscalerQuality::NativeAa:
        return "native_aa";
    case TemporalUpscalerQuality::Quality:
        return "quality";
    case TemporalUpscalerQuality::Balanced:
        return "balanced";
    case TemporalUpscalerQuality::Performance:
        return "performance";
    case TemporalUpscalerQuality::UltraPerformance:
        return "ultra_performance";
    }
    throw std::invalid_argument("Unknown temporal upscaler quality");
}

std::string_view temporalUpscalerQualityLabel(TemporalUpscalerQuality quality) {
    switch (quality) {
    case TemporalUpscalerQuality::NativeAa:
        return "Native AA (100%)";
    case TemporalUpscalerQuality::Quality:
        return "Quality (67%)";
    case TemporalUpscalerQuality::Balanced:
        return "Balanced (59%)";
    case TemporalUpscalerQuality::Performance:
        return "Performance (50%)";
    case TemporalUpscalerQuality::UltraPerformance:
        return "Ultra Performance (33%)";
    }
    throw std::invalid_argument("Unknown temporal upscaler quality");
}

double temporalUpscalerRenderScale(TemporalUpscalerQuality quality) {
    switch (quality) {
    case TemporalUpscalerQuality::NativeAa:
        return 1.0;
    case TemporalUpscalerQuality::Quality:
        return 1.0 / 1.5;
    case TemporalUpscalerQuality::Balanced:
        return 1.0 / 1.7;
    case TemporalUpscalerQuality::Performance:
        return 0.5;
    case TemporalUpscalerQuality::UltraPerformance:
        return 1.0 / 3.0;
    }
    throw std::invalid_argument("Unknown temporal upscaler quality");
}

TemporalUpscalerResolution
resolveTemporalUpscaler(TemporalUpscalerProvider requested,
                        const TemporalUpscalerAvailability& availability) {
    TemporalUpscalerResolution result;
    result.requested = requested;
    if (requested == TemporalUpscalerProvider::Off) {
        return result;
    }
    const auto reasonFor =
        [&](TemporalUpscalerProvider provider) -> const std::optional<std::string>& {
        return provider == TemporalUpscalerProvider::Fsr ? availability.fsrUnavailableReason
                                                         : availability.dlssUnavailableReason;
    };
    if (!reasonFor(requested).has_value()) {
        result.effective = requested;
        return result;
    }
    const TemporalUpscalerProvider alternative = requested == TemporalUpscalerProvider::Fsr
                                                     ? TemporalUpscalerProvider::Dlss
                                                     : TemporalUpscalerProvider::Fsr;
    result.fallbackReason = unavailableMessage(requested, reasonFor(requested));
    if (!reasonFor(alternative).has_value()) {
        result.effective = alternative;
        result.fallbackReason += "; using ";
        result.fallbackReason += temporalUpscalerProviderLabel(alternative);
        return result;
    }
    result.fallbackReason += "; " + unavailableMessage(alternative, reasonFor(alternative)) +
                             "; using the standard scaler";
    return result;
}

int temporalJitterPhaseCount(int renderWidth, int displayWidth) {
    if (renderWidth <= 0 || displayWidth <= 0) {
        throw std::invalid_argument("Temporal jitter requires positive render and display widths");
    }
    const double ratio = static_cast<double>(displayWidth) / static_cast<double>(renderWidth);
    return (std::max)(8, static_cast<int>(std::ceil(8.0 * ratio * ratio)));
}

std::array<double, 2> temporalJitterOffset(std::uint64_t frameIndex, int phaseCount) {
    if (phaseCount <= 0) {
        throw std::invalid_argument("Temporal jitter phase count must be positive");
    }
    const std::uint64_t index = frameIndex % static_cast<std::uint64_t>(phaseCount) + 1;
    return {halton(index, 2) - 0.5, halton(index, 3) - 0.5};
}

Matrix4 applyProjectionJitter(const Matrix4& projection, const std::array<double, 2>& jitterPixels,
                              int width, int height) {
    if (width <= 0 || height <= 0 || !std::isfinite(jitterPixels[0]) ||
        !std::isfinite(jitterPixels[1])) {
        throw std::invalid_argument("Temporal jitter requires finite offsets and a render extent");
    }
    const double offsetX = 2.0 * jitterPixels[0] / width;
    const double offsetY = -2.0 * jitterPixels[1] / height;
    Matrix4 result = projection;
    for (std::size_t column = 0; column < 4; ++column) {
        const std::size_t index = column * 4;
        result[index] += offsetX * projection[index + 3];
        result[index + 1] += offsetY * projection[index + 3];
    }
    if (!std::all_of(result.begin(), result.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Temporal jitter produced a non-finite projection");
    }
    return result;
}

std::optional<ReversedDepthPerspective>
describeReversedDepthPerspective(const Matrix4& projection) {
    // Column-major: clip.w = -view.z, depth = (a * z + b) / -z.
    const double a = projection[10];
    const double b = projection[14];
    if (projection[11] != -1.0 || !(projection[5] > 0.0) || !std::isfinite(a) ||
        !std::isfinite(b) || b <= 0.0 || a < 0.0) {
        return std::nullopt;
    }
    ReversedDepthPerspective result;
    result.nearPlane = b / (1.0 + a);
    result.farPlane = a > 0.0 ? b / a : std::numeric_limits<double>::infinity();
    result.verticalFieldOfViewRadians = 2.0 * std::atan(1.0 / projection[5]);
    if (!(result.nearPlane > 0.0) || !(result.farPlane > result.nearPlane)) {
        return std::nullopt;
    }
    return result;
}

} // namespace openbus::rendering
