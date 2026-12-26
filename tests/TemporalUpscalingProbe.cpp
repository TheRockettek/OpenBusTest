#include "render/motion/TemporalUpscaling.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

using namespace openbus::rendering;

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

Matrix4 identity() {
    Matrix4 matrix{};
    matrix[0] = matrix[5] = matrix[10] = matrix[15] = 1.0;
    return matrix;
}

void testParsingAndScales() {
    for (const auto provider : {TemporalUpscalerProvider::Off, TemporalUpscalerProvider::Fsr,
                                TemporalUpscalerProvider::Dlss}) {
        require(parseTemporalUpscalerProvider(temporalUpscalerProviderName(provider)) == provider,
                "provider names must round-trip");
    }
    double previous = 2.0;
    for (const auto quality :
         {TemporalUpscalerQuality::NativeAa, TemporalUpscalerQuality::Quality,
          TemporalUpscalerQuality::Balanced, TemporalUpscalerQuality::Performance,
          TemporalUpscalerQuality::UltraPerformance}) {
        require(parseTemporalUpscalerQuality(temporalUpscalerQualityName(quality)) == quality,
                "quality names must round-trip");
        const double scale = temporalUpscalerRenderScale(quality);
        require(scale < previous && scale > 0.3, "quality presets must decrease render scale");
        previous = scale;
    }
    require(temporalUpscalerRenderScale(TemporalUpscalerQuality::Performance) == 0.5,
            "performance renders at half resolution");
    bool rejected = false;
    try {
        static_cast<void>(parseTemporalUpscalerProvider("taa"));
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "unknown providers must be rejected");
}

void testFallbackOrder() {
    TemporalUpscalerAvailability none;
    none.fsrUnavailableReason = "shader compilation failed";
    none.dlssUnavailableReason = "requires an NVIDIA RTX GPU";

    TemporalUpscalerAvailability fsrOnly;
    fsrOnly.dlssUnavailableReason = "requires an NVIDIA RTX GPU";

    TemporalUpscalerAvailability all;

    auto result = resolveTemporalUpscaler(TemporalUpscalerProvider::Off, none);
    require(result.effective == TemporalUpscalerProvider::Off && result.fallbackReason.empty(),
            "off never falls back");
    result = resolveTemporalUpscaler(TemporalUpscalerProvider::Dlss, all);
    require(result.effective == TemporalUpscalerProvider::Dlss && result.fallbackReason.empty(),
            "available providers are used directly");
    result = resolveTemporalUpscaler(TemporalUpscalerProvider::Dlss, fsrOnly);
    require(result.effective == TemporalUpscalerProvider::Fsr &&
                result.fallbackReason.find("RTX") != std::string::npos,
            "DLSS falls back to FSR with a reason");
    TemporalUpscalerAvailability dlssOnly;
    dlssOnly.fsrUnavailableReason = "missing storage image support";
    result = resolveTemporalUpscaler(TemporalUpscalerProvider::Fsr, dlssOnly);
    require(result.effective == TemporalUpscalerProvider::Dlss,
            "FSR falls back to DLSS when only DLSS is available");
    result = resolveTemporalUpscaler(TemporalUpscalerProvider::Fsr, none);
    require(result.effective == TemporalUpscalerProvider::Off &&
                result.fallbackReason.find("standard scaler") != std::string::npos &&
                result.fallbackReason.find("shader compilation") != std::string::npos,
            "both providers unavailable falls back to the standard scaler");
}

void testJitterSequence() {
    require(temporalJitterPhaseCount(1920, 1920) == 8, "native AA uses eight phases");
    require(temporalJitterPhaseCount(960, 1920) == 32, "2x upscale uses 32 phases");
    std::set<std::pair<double, double>> unique;
    for (std::uint64_t frame = 0; frame < 32; ++frame) {
        const auto offset = temporalJitterOffset(frame, 32);
        require(offset[0] >= -0.5 && offset[0] < 0.5 && offset[1] >= -0.5 && offset[1] < 0.5,
                "jitter must stay within one render pixel");
        unique.emplace(offset[0], offset[1]);
    }
    require(unique.size() == 32, "Halton jitter must not repeat within a phase cycle");
    require(temporalJitterOffset(3, 8) == temporalJitterOffset(11, 8),
            "jitter repeats after the phase count");
    const auto first = temporalJitterOffset(0, 8);
    require(first[0] == 0.0 && std::abs(first[1] - (1.0 / 3.0 - 0.5)) < 1.0e-12,
            "the first sample is Halton index one");
}

void testProjectionJitter() {
    Matrix4 perspective = identity();
    perspective[11] = -1.0;
    perspective[15] = 0.0;
    require(applyProjectionJitter(perspective, {0.0, 0.0}, 800, 600) == perspective,
            "zero jitter must preserve the projection");
    const auto jittered = applyProjectionJitter(perspective, {0.25, -0.5}, 800, 600);
    for (std::size_t column = 0; column < 4; ++column) {
        const auto offset = column * 4;
        require(std::abs(jittered[offset] - perspective[offset] -
                         0.5 / 800.0 * perspective[offset + 3]) < 1.0e-12 &&
                    std::abs(jittered[offset + 1] - perspective[offset + 1] -
                             1.0 / 600.0 * perspective[offset + 3]) < 1.0e-12 &&
                    jittered[offset + 2] == perspective[offset + 2] &&
                    jittered[offset + 3] == perspective[offset + 3],
                "jitter must translate clip XY in render pixels without changing depth");
    }
    bool rejected = false;
    try {
        static_cast<void>(applyProjectionJitter(
            perspective, {0.0, std::numeric_limits<double>::infinity()}, 800, 600));
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "non-finite jitter must be rejected");
}

void testReversedDepthDescription() {
    const double nearPlane = 0.1;
    const double farPlane = 10000.0; // CameraMath far plane
    const Matrix4 source = makePerspectiveMatrix(1600.0, 900.0, 60.0, nearPlane);
    // Matches convertSourceProjectionToDiligent: z' = 0.5 * (w - z).
    Matrix4 reversed = source;
    for (std::size_t column = 0; column < 4; ++column) {
        const std::size_t offset = column * 4;
        reversed[offset + 2] = 0.5 * (source[offset + 3] - source[offset + 2]);
    }
    const auto description = describeReversedDepthPerspective(reversed);
    require(description.has_value(), "reversed-Z perspective must be recognized");
    require(std::abs(description->nearPlane - nearPlane) < 1.0e-6,
            "near plane must be recovered");
    require(description->farPlane > 1000.0 && std::isfinite(description->farPlane) &&
                std::abs(description->farPlane - farPlane) / farPlane < 1.0e-6,
            "far plane must be recovered");
    require(std::abs(description->verticalFieldOfViewRadians - 60.0 * 3.141592653589793 / 180.0) <
                1.0e-9,
            "vertical field of view must be recovered");
    require(!describeReversedDepthPerspective(identity()).has_value(),
            "orthographic matrices are not perspective");
}

} // namespace

int main() {
    try {
        testParsingAndScales();
        testFallbackOrder();
        testJitterSequence();
        testProjectionJitter();
        testReversedDepthDescription();
    } catch (const std::exception& error) {
        std::cerr << "TemporalUpscalingProbe failed: " << error.what() << '\n';
        return 1;
    }
    std::cout << "TemporalUpscalingProbe passed\n";
    return 0;
}
