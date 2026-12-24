#pragma once

#include "assets/TextureLoader.h"

#include <filesystem>
#include <memory>
#include <optional>
#include <stop_token>
#include <stdexcept>
#include <vector>

namespace gli {
class texture;
}

namespace Diligent {
struct IRenderDevice;
struct ITexture;
struct ITextureView;
} // namespace Diligent

namespace openbus::rendering {

struct TextureAsset;

class DiligentTextureCreationError final : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
};

namespace diligent_detail {
void validateTextureScale(double scale);
[[nodiscard]] std::size_t estimateRgbaTextureBytes(int width, int height, double scale,
                                                   bool generateMipmaps);
[[nodiscard]] std::optional<double> selectRgbaTextureScale(int width, int height,
                                                           double preferredScale,
                                                           bool generateMipmaps,
                                                           std::size_t availableBytes);
Image downsampleTextureMip(const Image& source);

struct PreparedRgbaMipChain {
    std::shared_ptr<const Image> source;
    std::optional<Image> scaledBase;
    double textureScale = 1.0;
    std::vector<Image> levels;
};

// CPU-only. The source must remain immutable for the lifetime of the returned chain.
[[nodiscard]] PreparedRgbaMipChain prepareRgbaMipChain(std::shared_ptr<const Image> source,
                                                       double textureScale = 1.0);
class MipPreparationEnvironmentError final : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
};
// Returns no chain when cancelled. Scaled work uses a temporary non-trapping
// nearest-rounding environment and restores the worker's previous environment.
[[nodiscard]] std::optional<PreparedRgbaMipChain>
prepareRgbaMipChainOnWorker(std::shared_ptr<const Image> source, double textureScale,
                            std::stop_token stop);
} // namespace diligent_detail

// Immutable Diligent 2D textures uploaded from decoded RGBA8 images or BC1-BC7
// compressed mip chains. Decoded images can opt into area-averaged mip generation.
// The texture and shader-resource view retain their device resources.
class DiligentTexture2D {
  public:
    DiligentTexture2D(Diligent::IRenderDevice& device, const Image& image,
                      bool generateMipmaps = false, double textureScale = 1.0);
    // Uploads a CPU-prepared mip chain; allocation retries may use a lower scale.
    DiligentTexture2D(Diligent::IRenderDevice& device,
                      const diligent_detail::PreparedRgbaMipChain& prepared);
    // Consumes prepared data so it can be released before a lower-scale allocation retry.
    DiligentTexture2D(Diligent::IRenderDevice& device,
                      diligent_detail::PreparedRgbaMipChain&& prepared);
    DiligentTexture2D(Diligent::IRenderDevice& device, const CompressedDds& image,
                      double textureScale = 1.0);
    DiligentTexture2D(Diligent::IRenderDevice& device, const gli::texture& image,
                      double textureScale = 1.0);
    ~DiligentTexture2D();
    DiligentTexture2D(const DiligentTexture2D&) = delete;
    DiligentTexture2D& operator=(const DiligentTexture2D&) = delete;

    // Loads through the engine texture-asset loader. generateMipmaps affects decoded images
    // only; compressed inputs retain their authored mip chains. Failures are reported as
    // exceptions.
    [[nodiscard]] static std::unique_ptr<DiligentTexture2D> load(Diligent::IRenderDevice& device,
                                                                 const std::filesystem::path& path,
                                                                 bool generateMipmaps = false,
                                                                 double textureScale = 1.0);
    // Uploads an already decoded asset on the render thread, preserving authored DDS mip chains.
    [[nodiscard]] static std::unique_ptr<DiligentTexture2D>
    upload(Diligent::IRenderDevice& device, const TextureAsset& asset,
           const std::filesystem::path& sourcePath, bool generateMipmaps = false,
           double textureScale = 1.0);

    [[nodiscard]] Diligent::ITextureView& shaderResourceView() const;
    [[nodiscard]] std::size_t estimatedGpuBytes() const noexcept;
    [[nodiscard]] double effectiveTextureScale() const noexcept;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    [[nodiscard]] Diligent::IRenderDevice& owningDevice() const;
    friend class DiligentTexturedMeshRenderer;
};

} // namespace openbus::rendering
