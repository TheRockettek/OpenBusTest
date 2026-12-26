#pragma once

#include "core/WeatherState.h"
#include "render/camera/CameraMath.h"
#include "render/diligent/DiligentMultisampling.h"
#include "render/diligent/DiligentSceneLighting.h"
#include "render/diligent/DiligentTexturedMesh.h"

#include <Graphics/GraphicsEngine/interface/GraphicsTypes.h>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>

namespace Diligent {
struct IDeviceContext;
struct IRenderDevice;
} // namespace Diligent

namespace openbus::rendering {

// Low draws a flat single-sample cloud layer; Medium and High ray-march a sunlit volumetric
// slab (with more samples on High) and motion-stretch precipitation.
enum class DiligentWeatherQuality : std::uint8_t {
    Low,
    Medium,
    High,
};

class DiligentWeatherClouds final {
  public:
    DiligentWeatherClouds(Diligent::IRenderDevice& device, Diligent::TEXTURE_FORMAT colorFormat,
                          DiligentMultisampling multisampling, bool includeLinearDepth,
                          bool colorOnly = false);
    ~DiligentWeatherClouds();
    DiligentWeatherClouds(const DiligentWeatherClouds&) = delete;
    DiligentWeatherClouds& operator=(const DiligentWeatherClouds&) = delete;

    // Draws the cloud layers and the fog/haze veil over the sky. Returns false when there is
    // neither a cloud layer nor sky-visible fog.
    bool draw(Diligent::IDeviceContext& context, const Matrix4& view, const Matrix4& projection,
              const DiligentWeatherFog& fog, const DiligentWeatherAtmosphere& atmosphere,
              const std::array<double, 3>& sunDirection, DiligentWeatherQuality quality,
              std::optional<WeatherCloudType> type, std::optional<double> baseAboveGroundMeters,
              std::optional<double> windDirectionDegrees,
              std::optional<double> windSpeedMetersPerSecond, std::optional<double> brightness,
              double groundHeightMeters, double simulationSeconds);

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace openbus::rendering
