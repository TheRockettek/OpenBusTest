#include "app/render/detail/DiligentFrameRendererImpl.h"

namespace openbus::rendering {

bool DiligentFrameRenderer::drawWeatherClouds(std::optional<WeatherCloudType> type,
                                              std::optional<double> baseAboveGroundMeters,
                                              std::optional<double> windDirectionDegrees,
                                              std::optional<double> windSpeedMetersPerSecond,
                                              std::optional<double> brightness,
                                              double groundHeightMeters, double simulationSeconds) {
    impl_->requireActiveScene("Weather cloud draw");
    if (!impl_->activeEnvironment) {
        throw std::logic_error("Diligent weather clouds require an active scene environment");
    }
    const MotionDataFrame& frame = impl_->scene.frameData();
    const auto& environment = *impl_->activeEnvironment;
    return impl_->weatherClouds->draw(
        impl_->frame.immediateContext(), frame.currentView, frame.currentProjection,
        environment.fog, environment.atmosphere, environment.sunDirection, impl_->weatherQuality,
        type, baseAboveGroundMeters, windDirectionDegrees, windSpeedMetersPerSecond, brightness,
        groundHeightMeters, simulationSeconds);
}

bool DiligentFrameRenderer::drawWeatherCloudsInReflection(
    const Matrix4& view, const Matrix4& projection, const DiligentSceneEnvironment& environment,
    std::optional<WeatherCloudType> type, std::optional<double> baseAboveGroundMeters,
    std::optional<double> windDirectionDegrees, std::optional<double> windSpeedMetersPerSecond,
    std::optional<double> brightness, double groundHeightMeters, double simulationSeconds) {
    impl_->requireActiveScene("Reflection weather cloud draw");
    if (!impl_->reflectionPassActive) {
        throw std::logic_error("Reflection weather clouds require an active reflection target");
    }
    // Reflections are small and blurred; High's extra samples are not visible there.
    const DiligentWeatherQuality quality =
        std::min(impl_->weatherQuality, DiligentWeatherQuality::Medium);
    return impl_->reflectionWeatherClouds->draw(
        impl_->frame.immediateContext(), view, projection, environment.fog, environment.atmosphere,
        environment.sunDirection, quality, type, baseAboveGroundMeters, windDirectionDegrees,
        windSpeedMetersPerSecond, brightness, groundHeightMeters, simulationSeconds);
}

bool DiligentFrameRenderer::drawWeatherPrecipitation(int type, double rate,
                                                     double simulationSeconds,
                                                     std::optional<double> windDirectionDegrees,
                                                     std::optional<double> windSpeedMetersPerSecond,
                                                     std::optional<double> brightness) {
    impl_->requireActiveScene("Weather precipitation draw");
    if (!impl_->activeEnvironment) {
        throw std::logic_error("Diligent precipitation requires an active scene environment");
    }
    const MotionDataFrame& frame = impl_->scene.frameData();
    return impl_->weatherPrecipitation->draw(
        impl_->frame.immediateContext(), frame.currentView, frame.currentProjection,
        static_cast<Diligent::Uint32>(frame.width), static_cast<Diligent::Uint32>(frame.height),
        impl_->activeEnvironment->fog, impl_->activeEnvironment->atmosphere, impl_->weatherQuality,
        type, rate, simulationSeconds, windDirectionDegrees, windSpeedMetersPerSecond, brightness);
}

DiligentHumanPoseHistory& DiligentFrameRenderer::humanPoseHistory() {
    impl_->requireActiveScene("Human pose history access");
    return impl_->humanPoseHistory;
}

} // namespace openbus::rendering
