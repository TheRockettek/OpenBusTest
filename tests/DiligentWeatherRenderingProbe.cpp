#include "app/window/DiligentWindowBridge.h"
#include "render/camera/CameraMath.h"
#include "render/diligent/DiligentVulkanFrame.h"
#include "render/diligent/DiligentWeatherClouds.h"
#include "render/diligent/DiligentWeatherPrecipitation.h"

#include <Common/interface/RefCntAutoPtr.hpp>
#include <Graphics/GraphicsEngine/interface/DeviceContext.h>
#include <Graphics/GraphicsEngine/interface/RenderDevice.h>
#include <Graphics/GraphicsEngine/interface/Texture.h>

#include <GLFW/glfw3.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using namespace Diligent;
using namespace openbus::rendering;

constexpr Uint32 targetSize = 256;

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

struct Target {
    RefCntAutoPtr<ITexture> texture;
    ITextureView* view = nullptr;
};

Target makeTarget(IRenderDevice& device, TEXTURE_FORMAT format, BIND_FLAGS bind,
                  const char* name) {
    TextureDesc desc;
    desc.Name = name;
    desc.Type = RESOURCE_DIM_TEX_2D;
    desc.Width = targetSize;
    desc.Height = targetSize;
    desc.MipLevels = 1;
    desc.Format = format;
    desc.BindFlags = bind;
    Target target;
    device.CreateTexture(desc, nullptr, &target.texture);
    require(static_cast<bool>(target.texture), std::string("Failed to create ") + name);
    target.view = target.texture->GetDefaultView(bind == BIND_DEPTH_STENCIL
                                                     ? TEXTURE_VIEW_DEPTH_STENCIL
                                                     : TEXTURE_VIEW_RENDER_TARGET);
    require(target.view != nullptr, std::string("Missing view for ") + name);
    return target;
}

class Readback {
  public:
    explicit Readback(IRenderDevice& device) {
        TextureDesc desc;
        desc.Name = "Weather probe readback";
        desc.Type = RESOURCE_DIM_TEX_2D;
        desc.Width = targetSize;
        desc.Height = targetSize;
        desc.MipLevels = 1;
        desc.Format = TEX_FORMAT_RGBA8_UNORM;
        desc.Usage = USAGE_STAGING;
        desc.CPUAccessFlags = CPU_ACCESS_READ;
        device.CreateTexture(desc, nullptr, &staging_);
        require(static_cast<bool>(staging_), "Failed to create weather readback texture");
    }

    std::vector<std::array<std::uint8_t, 4>> read(IDeviceContext& context, ITexture& source) {
        CopyTextureAttribs copy;
        copy.pSrcTexture = &source;
        copy.SrcTextureTransitionMode = RESOURCE_STATE_TRANSITION_MODE_TRANSITION;
        copy.pDstTexture = staging_;
        copy.DstTextureTransitionMode = RESOURCE_STATE_TRANSITION_MODE_TRANSITION;
        context.CopyTexture(copy);
        context.WaitForIdle();
        MappedTextureSubresource mapped;
        context.MapTextureSubresource(staging_, 0, 0, MAP_READ, MAP_FLAG_NONE, nullptr, mapped);
        require(mapped.pData != nullptr, "Failed to map weather readback");
        std::vector<std::array<std::uint8_t, 4>> pixels(targetSize * targetSize);
        for (Uint32 y = 0; y < targetSize; ++y) {
            const auto* row = static_cast<const std::uint8_t*>(mapped.pData) + y * mapped.Stride;
            for (Uint32 x = 0; x < targetSize; ++x) {
                pixels[y * targetSize + x] = {row[x * 4], row[x * 4 + 1], row[x * 4 + 2],
                                              row[x * 4 + 3]};
            }
        }
        context.UnmapTextureSubresource(staging_, 0, 0);
        return pixels;
    }

  private:
    RefCntAutoPtr<ITexture> staging_;
};

struct ImageStats {
    double meanRed = 0.0;
    double meanGreen = 0.0;
    double meanBlue = 0.0;
    double minimumLuma = 255.0;
    double maximumLuma = 0.0;
    int litPixels = 0;
};

// Set OPENBUS_WEATHER_PROBE_DUMP to a directory to write each rendered image as a PPM.
void dumpImage(const std::vector<std::array<std::uint8_t, 4>>& pixels, const std::string& name) {
    const char* directory = std::getenv("OPENBUS_WEATHER_PROBE_DUMP");
    if (directory == nullptr) {
        return;
    }
    std::ofstream file(std::string(directory) + "/" + name + ".ppm", std::ios::binary);
    file << "P6\n" << targetSize << ' ' << targetSize << "\n255\n";
    for (const auto& pixel : pixels) {
        file.write(reinterpret_cast<const char*>(pixel.data()), 3);
    }
}

ImageStats statistics(const std::vector<std::array<std::uint8_t, 4>>& pixels) {
    ImageStats stats;
    for (const auto& pixel : pixels) {
        stats.meanRed += pixel[0];
        stats.meanGreen += pixel[1];
        stats.meanBlue += pixel[2];
        const double luma = 0.2126 * pixel[0] + 0.7152 * pixel[1] + 0.0722 * pixel[2];
        stats.minimumLuma = std::min(stats.minimumLuma, luma);
        stats.maximumLuma = std::max(stats.maximumLuma, luma);
        if (luma >= 2.0) {
            ++stats.litPixels;
        }
    }
    const double count = static_cast<double>(pixels.size());
    stats.meanRed /= count;
    stats.meanGreen /= count;
    stats.meanBlue /= count;
    return stats;
}

DiligentWeatherFog clearFog() {
    DiligentWeatherFog fog;
    fog.color = {0.6F, 0.69F, 0.82F};
    fog.density = static_cast<float>(3.912 / 20000.0);
    fog.layerHeight = -1.0F;
    fog.cameraHeight = 2.0F;
    return fog;
}

DiligentWeatherAtmosphere daylight() {
    DiligentWeatherAtmosphere atmosphere;
    atmosphere.sunColor = {0.9F, 0.85F, 0.75F};
    atmosphere.ambientColor = {0.42F, 0.48F, 0.58F};
    return atmosphere;
}

void setViewport(IDeviceContext& context) {
    const Viewport viewport{0.0F, 0.0F, static_cast<float>(targetSize),
                            static_cast<float>(targetSize), 0.0F, 1.0F};
    context.SetViewports(1, &viewport, targetSize, targetSize);
}

void verifyClouds(IRenderDevice& device, IDeviceContext& context) {
    const Target color = makeTarget(device, TEX_FORMAT_RGBA8_UNORM, BIND_RENDER_TARGET,
                                    "Weather cloud colour");
    Readback readback(device);
    DiligentWeatherClouds clouds(device, TEX_FORMAT_RGBA8_UNORM, DiligentMultisampling{}, false,
                                 true);
    const auto projection = makePerspectiveMatrix(targetSize, targetSize, 90.0);
    const auto lookUp = makeLookDirectionMatrix({0.0, 0.0, 2.0}, {0.0, 0.05, 1.0},
                                                {0.0, 1.0, 0.0});
    const auto lookAhead =
        makeLookDirectionMatrix({0.0, 0.0, 2.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0});
    const std::array<double, 3> sun = {0.3, 0.4, 0.866};

    const auto render = [&](const Matrix4& view, const DiligentWeatherFog& fog,
                            DiligentWeatherQuality quality,
                            std::optional<openbus::WeatherCloudType> type, double base,
                            bool expectDrawn, double ground = 0.0) {
        ITextureView* colorView = color.view;
        context.SetRenderTargets(1, &colorView, nullptr,
                                 RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
        setViewport(context);
        const float black[] = {0.0F, 0.0F, 0.0F, 1.0F};
        context.ClearRenderTarget(color.view, black, RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
        const bool drawn = clouds.draw(context, view, projection, fog, daylight(), sun, quality,
                                       type, base, 225.0, 6.0, 1.0, ground, 120.0);
        require(drawn == expectDrawn, "Cloud draw result is unexpected");
        const auto pixels = readback.read(context, *color.texture);
        static int index = 0;
        dumpImage(pixels, "clouds" + std::to_string(index++));
        return statistics(pixels);
    };

    for (const auto quality : {DiligentWeatherQuality::Low, DiligentWeatherQuality::Medium,
                               DiligentWeatherQuality::High}) {
        const auto overcast =
            render(lookUp, clearFog(), quality, openbus::WeatherCloudType::Overcast1, 800.0, true);
        std::cout << "overcast q" << static_cast<int>(quality) << " mean " << overcast.meanRed
                  << ' ' << overcast.meanGreen << ' ' << overcast.meanBlue << " luma "
                  << overcast.minimumLuma << '-' << overcast.maximumLuma << '\n';
        require(overcast.meanGreen > 60.0, "Overcast sky is not covered by cloud");
        require(std::abs(overcast.meanRed - overcast.meanBlue) < 70.0,
                "Overcast cloud colour is not neutral");

        const auto broken = render(lookUp, clearFog(), quality,
                                   openbus::WeatherCloudType::Cumulus3, 1500.0, true);
        std::cout << "broken q" << static_cast<int>(quality) << " mean " << broken.meanGreen
                  << " luma " << broken.minimumLuma << '-' << broken.maximumLuma << '\n';
        require(broken.maximumLuma > 30.0, "Broken cumulus produced no visible cloud");

        // A cloud layer below the camera (e.g. a valley deck) is hidden from an upward view.
        const auto below = render(lookUp, clearFog(), quality,
                                  openbus::WeatherCloudType::Overcast1, 100.0, true, -3000.0);
        require(below.meanGreen < 3.0, "Cloud layer below the camera is visible from above");
    }

    // Clear air with no clouds has nothing to draw over the sky texture.
    static_cast<void>(render(lookUp, clearFog(), DiligentWeatherQuality::Medium, std::nullopt,
                             1500.0, false));

    // Haze veils the horizon toward the fog colour, more strongly than the zenith.
    DiligentWeatherFog haze = clearFog();
    haze.density = static_cast<float>(3.912 / 5000.0);
    const auto horizon =
        render(lookAhead, haze, DiligentWeatherQuality::Medium, std::nullopt, 1500.0, true);
    const auto zenith =
        render(lookUp, haze, DiligentWeatherQuality::Medium, std::nullopt, 1500.0, true);
    std::cout << "haze horizon " << horizon.meanGreen << " zenith " << zenith.meanGreen << '\n';
    require(horizon.meanGreen > 60.0, "Haze does not veil the horizon");
    require(horizon.meanGreen > zenith.meanGreen + 20.0, "Haze is not thicker at the horizon");
    require(horizon.meanBlue > horizon.meanRed, "Haze colour lost its blue tint");
}

void verifyPrecipitation(IRenderDevice& device, IDeviceContext& context) {
    const Target color = makeTarget(device, TEX_FORMAT_RGBA8_UNORM, BIND_RENDER_TARGET,
                                    "Weather precipitation colour");
    const Target motion = makeTarget(device, TEX_FORMAT_RG32_FLOAT, BIND_RENDER_TARGET,
                                     "Weather precipitation motion");
    const Target validity = makeTarget(device, TEX_FORMAT_R8_UNORM, BIND_RENDER_TARGET,
                                       "Weather precipitation validity");
    const Target depth = makeTarget(device, TEX_FORMAT_D32_FLOAT, BIND_DEPTH_STENCIL,
                                    "Weather precipitation depth");
    Readback readback(device);
    DiligentWeatherPrecipitation precipitation(device, TEX_FORMAT_RGBA8_UNORM,
                                               DiligentMultisampling{}, false);
    const auto projection = makePerspectiveMatrix(targetSize, targetSize, 70.0);

    const auto render = [&](DiligentWeatherQuality quality, int type, double rate,
                            double seconds, double eyeY) {
        ITextureView* targets[] = {color.view, motion.view, validity.view};
        context.SetRenderTargets(3, targets, depth.view,
                                 RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
        setViewport(context);
        const float black[] = {0.0F, 0.0F, 0.0F, 1.0F};
        for (auto* target : targets) {
            context.ClearRenderTarget(target, black, RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
        }
        context.ClearDepthStencil(depth.view, CLEAR_DEPTH_FLAG, 0.0F, 0,
                                  RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
        const auto view =
            makeLookDirectionMatrix({0.0, eyeY, 2.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0});
        const bool drawn =
            precipitation.draw(context, view, projection, targetSize, targetSize, clearFog(),
                               daylight(), quality, type, rate, seconds, 270.0, 4.0, 1.0);
        require(drawn == (type != 0 && rate > 0.0), "Precipitation draw result is unexpected");
        const auto pixels = readback.read(context, *color.texture);
        if (drawn) {
            dumpImage(pixels, "precip_q" + std::to_string(static_cast<int>(quality)) + "_t" +
                                  std::to_string(type));
        }
        return statistics(pixels);
    };

    for (const auto quality : {DiligentWeatherQuality::Low, DiligentWeatherQuality::Medium,
                               DiligentWeatherQuality::High}) {
        for (const int type : {1, 2}) {
            // Two frames: the second has a camera velocity history (driving at 15 m/s).
            static_cast<void>(render(quality, type, 0.8, 10.0, 0.0));
            const auto frame = render(quality, type, 0.8, 10.02, 0.3);
            std::cout << (type == 1 ? "rain" : "snow") << " q" << static_cast<int>(quality)
                      << " lit " << frame.litPixels << " mean " << frame.meanGreen << '\n';
            require(frame.litPixels > 200, "Precipitation is not visible");
            require(frame.meanGreen < 200.0, "Precipitation covers the whole view");
        }
    }
    static_cast<void>(render(DiligentWeatherQuality::Medium, 1, 0.0, 11.0, 0.0));
}

} // namespace

int main() {
    if (glfwInit() != GLFW_TRUE || glfwVulkanSupported() != GLFW_TRUE) {
        std::cerr << "Diligent weather render probe skipped: Vulkan is unavailable\n";
        glfwTerminate();
        return 77;
    }
    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    GLFWwindow* const window =
        glfwCreateWindow(64, 64, "OpenBus weather probe", nullptr, nullptr);
    if (window == nullptr) {
        std::cerr << "Diligent weather render probe skipped: hidden window unavailable\n";
        glfwTerminate();
        return 77;
    }
    int result = 0;
    try {
        const auto configuration = openbus::app::makeDiligentWindowConfiguration(*window, 64, 64);
        DiligentVulkanFrame frame(configuration.nativeWindow, configuration.swapChainDesc);
        // Every render-target layout variant must compile.
        for (const bool linearDepth : {false, true}) {
            DiligentWeatherClouds clouds(frame.device(), TEX_FORMAT_RGBA16_FLOAT,
                                         DiligentMultisampling{}, linearDepth);
            DiligentWeatherPrecipitation precipitation(frame.device(), TEX_FORMAT_RGBA16_FLOAT,
                                                       DiligentMultisampling{}, linearDepth);
        }
        verifyClouds(frame.device(), frame.immediateContext());
        verifyPrecipitation(frame.device(), frame.immediateContext());
        std::cout << "Diligent weather rendering checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << "Diligent weather render probe failed: " << error.what() << '\n';
        result = 1;
    }
    glfwDestroyWindow(window);
    glfwTerminate();
    return result;
}
