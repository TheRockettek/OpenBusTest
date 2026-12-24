#include "render/diligent/DiligentTexture2D.h"

#include "assets/TextureAssetLoader.h"
#include "core/Logger.h"
#include "core/PerfTrace.h"
#include "core/Utf8Path.h"
#include "render/diligent/DiligentTextureCompression.h"

#include <Common/interface/RefCntAutoPtr.hpp>
#include <Graphics/GraphicsEngine/interface/RenderDevice.h>
#include <Graphics/GraphicsEngine/interface/Texture.h>
#include <Graphics/GraphicsEngine/interface/TextureView.h>
#include <gli/gli.hpp>

#include <algorithm>
#include <array>
#include <cfenv>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifdef OPENBUS_MIP_CANCELLATION_PROBE_HOOKS
void mipCancellationProbeChunk();
#endif

#ifdef OPENBUS_TEXTURE_ALLOCATION_PROBE_HOOKS
bool textureAllocationProbeShouldFail(std::uint32_t width, std::uint32_t height);
#endif

namespace openbus::rendering {
namespace {

struct MipPreparationCancelled {};

void checkMipCancellation(std::stop_token stop) {
    if (stop.stop_requested()) {
        throw MipPreparationCancelled{};
    }
}

} // namespace

void diligent_detail::validateTextureScale(double scale) {
    if (!std::isfinite(scale) || scale < 0.25 || scale > 1.0) {
        throw std::invalid_argument("Diligent texture scale must be between 0.25 and 1.0");
    }
}

std::size_t diligent_detail::estimateRgbaTextureBytes(int width, int height, double scale,
                                                      bool generateMipmaps) {
    validateTextureScale(scale);
    if (width <= 0 || height <= 0) {
        throw std::invalid_argument("RGBA texture dimensions must be positive");
    }
    int scaledWidth = std::max(1, static_cast<int>(std::lround(width * scale)));
    int scaledHeight = std::max(1, static_cast<int>(std::lround(height * scale)));
    std::size_t totalBytes = 0;
    while (true) {
        std::size_t levelBytes = 0;
        if (!checkedTextureBufferSize(static_cast<std::size_t>(scaledWidth),
                                      static_cast<std::size_t>(scaledHeight), 4, levelBytes) ||
            totalBytes > std::numeric_limits<std::size_t>::max() - levelBytes) {
            throw std::length_error("RGBA texture byte estimate exceeds the supported range");
        }
        totalBytes += levelBytes;
        if (!generateMipmaps || (scaledWidth == 1 && scaledHeight == 1)) {
            return totalBytes;
        }
        scaledWidth = std::max(1, scaledWidth / 2);
        scaledHeight = std::max(1, scaledHeight / 2);
    }
}

std::optional<double> diligent_detail::selectRgbaTextureScale(int width, int height,
                                                              double preferredScale,
                                                              bool generateMipmaps,
                                                              std::size_t availableBytes) {
    validateTextureScale(preferredScale);
    double scale = preferredScale;
    while (estimateRgbaTextureBytes(width, height, scale, generateMipmaps) > availableBytes) {
        if (scale <= 0.25) {
            return std::nullopt;
        }
        scale = std::max(0.25, scale * 0.5);
    }
    return scale;
}

namespace {

Image downsampleTextureMipCancellable(const Image& source, std::stop_token stop) {
    checkMipCancellation(stop);
    Image mip;
    mip.width = std::max(1, source.width / 2);
    mip.height = std::max(1, source.height / 2);
    std::size_t byteCount = 0;
    if (!checkedTextureBufferSize(static_cast<std::size_t>(mip.width),
                                  static_cast<std::size_t>(mip.height), 4, byteCount)) {
        throw std::length_error("Diligent generated mip level exceeds the upload limit");
    }
    mip.rgba.resize(byteCount);
    if (source.width >= 2 && source.height >= 2 && source.width % 2 == 0 &&
        source.height % 2 == 0) {
        TraceScope evenTrace("render", "DiligentTexture2D.downsampleEven");
        const std::size_t sourceRowBytes = static_cast<std::size_t>(source.width) * 4;
        const std::size_t destinationRowBytes = static_cast<std::size_t>(mip.width) * 4;
        for (int y = 0; y < mip.height; ++y) {
            checkMipCancellation(stop);
            const auto* top = source.rgba.data() + static_cast<std::size_t>(y) * 2 * sourceRowBytes;
            const auto* bottom = top + sourceRowBytes;
            auto* destination = mip.rgba.data() + static_cast<std::size_t>(y) * destinationRowBytes;
            for (int x = 0; x < mip.width;) {
                checkMipCancellation(stop);
#ifdef OPENBUS_MIP_CANCELLATION_PROBE_HOOKS
                mipCancellationProbeChunk();
#endif
                const int end = x + std::min(mip.width - x, 4096);
                for (; x < end; ++x) {
                    const std::size_t sourceOffset = static_cast<std::size_t>(x) * 8;
                    const std::size_t destinationOffset = static_cast<std::size_t>(x) * 4;
                    for (std::size_t channel = 0; channel < 4; ++channel) {
                        const unsigned sum =
                            top[sourceOffset + channel] + top[sourceOffset + channel + 4] +
                            bottom[sourceOffset + channel] + bottom[sourceOffset + channel + 4];
                        destination[destinationOffset + channel] =
                            static_cast<std::uint8_t>((sum + 2) / 4);
                    }
                }
            }
        }
        return mip;
    }
    TraceScope weightedTrace("render", "DiligentTexture2D.downsampleWeighted");
    // An odd axis of length 2n+1 covers three texels with weights n-i, n, i+1.
    const auto axisWeights = [](int coordinate, int sourceSize, int mipSize) {
        if (sourceSize == 1) {
            return std::array<std::uint64_t, 3>{1, 0, 0};
        }
        if (sourceSize % 2 == 0) {
            return std::array<std::uint64_t, 3>{1, 1, 0};
        }
        return std::array<std::uint64_t, 3>{static_cast<std::uint64_t>(mipSize - coordinate),
                                            static_cast<std::uint64_t>(mipSize),
                                            static_cast<std::uint64_t>(coordinate + 1)};
    };
    const int columns = source.width == 1 ? 1 : (source.width % 2 == 0 ? 2 : 3);
    const int rows = source.height == 1 ? 1 : (source.height % 2 == 0 ? 2 : 3);
    const std::uint64_t totalWeight =
        static_cast<std::uint64_t>(source.width == 1 ? 1
                                                     : (source.width % 2 == 0 ? 2 : source.width)) *
        static_cast<std::uint64_t>(
            source.height == 1 ? 1 : (source.height % 2 == 0 ? 2 : source.height));
    const std::size_t sourceRowBytes = static_cast<std::size_t>(source.width) * 4;
    for (int y = 0; y < mip.height; ++y) {
        checkMipCancellation(stop);
        const auto weightsY = axisWeights(y, source.height, mip.height);
        const std::size_t sourceRow =
            static_cast<std::size_t>(source.height == 1 ? 0 : y * 2) * sourceRowBytes;
        for (int x = 0; x < mip.width;) {
            checkMipCancellation(stop);
#ifdef OPENBUS_MIP_CANCELLATION_PROBE_HOOKS
            mipCancellationProbeChunk();
#endif
            const int end = x + std::min(mip.width - x, 4096);
            for (; x < end; ++x) {
                const auto weightsX = axisWeights(x, source.width, mip.width);
                const std::size_t sourceColumn =
                    static_cast<std::size_t>(source.width == 1 ? 0 : x * 2) * 4;
                std::array<std::uint64_t, 4> sums = {};
                for (int sy = 0; sy < rows; ++sy) {
                    for (int sx = 0; sx < columns; ++sx) {
                        const std::uint64_t weight = weightsX[static_cast<std::size_t>(sx)] *
                                                     weightsY[static_cast<std::size_t>(sy)];
                        const std::size_t sourceOffset =
                            sourceRow + static_cast<std::size_t>(sy) * sourceRowBytes +
                            sourceColumn + static_cast<std::size_t>(sx) * 4;
                        for (std::size_t channel = 0; channel < sums.size(); ++channel) {
                            sums[channel] += source.rgba[sourceOffset + channel] * weight;
                        }
                    }
                }
                const std::size_t destinationOffset =
                    (static_cast<std::size_t>(y) * static_cast<std::size_t>(mip.width) +
                     static_cast<std::size_t>(x)) *
                    4;
                for (std::size_t channel = 0; channel < sums.size(); ++channel) {
                    mip.rgba[destinationOffset + channel] =
                        static_cast<std::uint8_t>((sums[channel] + totalWeight / 2) / totalWeight);
                }
            }
        }
    }
    return mip;
}

} // namespace

Image diligent_detail::downsampleTextureMip(const Image& source) {
    return downsampleTextureMipCancellable(source, {});
}

namespace {

void validateRgbaImage(const Image& image) {
    std::size_t expectedBytes = 0;
    if (image.width <= 0 || image.height <= 0 ||
        !checkedTextureBufferSize(static_cast<std::size_t>(image.width),
                                  static_cast<std::size_t>(image.height), 4, expectedBytes) ||
        image.rgba.size() != expectedBytes) {
        throw std::invalid_argument("Diligent texture requires a valid decoded RGBA image");
    }
}

std::vector<Image> generateRgbaMipLevels(const Image& baseImage, std::stop_token stop = {}) {
    TraceScope mipTrace("render", "DiligentTexture2D.generateRgbaMips");
    std::size_t maximumMipLevels = 1;
    for (int dimension = std::max(baseImage.width, baseImage.height); dimension > 1;
         dimension >>= 1) {
        ++maximumMipLevels;
    }
    std::vector<Image> mipImages;
    mipImages.reserve(maximumMipLevels - 1);
    std::size_t totalBytes = baseImage.rgba.size();
    const Image* previous = &baseImage;
    while (previous->width > 1 || previous->height > 1) {
        Image mip = downsampleTextureMipCancellable(*previous, stop);
        if (mip.rgba.size() > MAX_TEXTURE_BUFFER_BYTES - totalBytes) {
            throw std::length_error("Diligent generated mip chain exceeds the upload limit");
        }
        totalBytes += mip.rgba.size();
        mipImages.push_back(std::move(mip));
        previous = &mipImages.back();
    }
    return mipImages;
}

const Image& validatePreparedMipChain(const diligent_detail::PreparedRgbaMipChain& prepared) {
    if (!prepared.source) {
        throw std::invalid_argument("Diligent prepared mip chain has no source image");
    }
    const Image& source = *prepared.source;
    validateRgbaImage(source);
    diligent_detail::validateTextureScale(prepared.textureScale);
    if ((prepared.textureScale == 1.0 && prepared.scaledBase) ||
        (prepared.textureScale != 1.0 && !prepared.scaledBase)) {
        throw std::invalid_argument("Diligent prepared mip chain has an invalid scaled base");
    }
    const Image& base = prepared.scaledBase ? *prepared.scaledBase : source;
    validateRgbaImage(base);
    if (base.width !=
            std::max(1, static_cast<int>(std::lround(source.width * prepared.textureScale))) ||
        base.height !=
            std::max(1, static_cast<int>(std::lround(source.height * prepared.textureScale)))) {
        throw std::invalid_argument("Diligent prepared mip chain has invalid base dimensions");
    }
    int width = base.width;
    int height = base.height;
    std::size_t totalBytes = base.rgba.size();
    for (const Image& mip : prepared.levels) {
        if (width == 1 && height == 1) {
            throw std::invalid_argument("Diligent prepared mip chain has too many levels");
        }
        width = std::max(1, width / 2);
        height = std::max(1, height / 2);
        validateRgbaImage(mip);
        if (mip.width != width || mip.height != height ||
            mip.rgba.size() > MAX_TEXTURE_BUFFER_BYTES - totalBytes) {
            throw std::invalid_argument("Diligent prepared mip chain has invalid dimensions");
        }
        totalBytes += mip.rgba.size();
    }
    if (width != 1 || height != 1) {
        throw std::invalid_argument("Diligent prepared mip chain is incomplete");
    }
    return source;
}

std::optional<diligent_detail::PreparedRgbaMipChain>
prepareMipChain(std::shared_ptr<const Image> source, double textureScale, std::stop_token stop) {
    if (stop.stop_requested()) {
        return std::nullopt;
    }
    if (!source) {
        throw std::invalid_argument("Diligent mip preparation requires a source image");
    }
    diligent_detail::validateTextureScale(textureScale);
    validateRgbaImage(*source);
    diligent_detail::PreparedRgbaMipChain prepared;
    prepared.source = std::move(source);
    prepared.textureScale = textureScale;
    if (textureScale != 1.0) {
        Image scaled;
        if (!TextureLoader::scaleImage(*prepared.source, textureScale, scaled, stop)) {
            if (stop.stop_requested()) {
                return std::nullopt;
            }
            throw std::runtime_error("Failed to scale decoded Diligent texture");
        }
        prepared.scaledBase = std::move(scaled);
    }
    try {
        prepared.levels = generateRgbaMipLevels(
            prepared.scaledBase ? *prepared.scaledBase : *prepared.source, stop);
    } catch (const MipPreparationCancelled&) {
        return std::nullopt;
    }
    if (stop.stop_requested()) {
        return std::nullopt;
    }
    return prepared;
}

} // namespace

diligent_detail::PreparedRgbaMipChain
diligent_detail::prepareRgbaMipChain(std::shared_ptr<const Image> source, double textureScale) {
    return prepareMipChain(std::move(source), textureScale, {}).value();
}

std::optional<diligent_detail::PreparedRgbaMipChain>
diligent_detail::prepareRgbaMipChainOnWorker(std::shared_ptr<const Image> source,
                                             double textureScale, std::stop_token stop) {
    if (textureScale == 1.0 || stop.stop_requested()) {
        return prepareMipChain(std::move(source), textureScale, stop);
    }
    std::fenv_t original;
    if (std::fegetenv(&original) != 0) {
        throw MipPreparationEnvironmentError(
            "Cannot inspect the worker floating-point environment");
    }
    if (std::fesetenv(FE_DFL_ENV) != 0) {
        if (std::fesetenv(&original) != 0) {
            throw std::runtime_error("Cannot restore the worker floating-point environment");
        }
        throw MipPreparationEnvironmentError("Cannot mask worker floating-point exceptions");
    }
    try {
        if (std::fesetround(FE_TONEAREST) != 0) {
            throw MipPreparationEnvironmentError("Cannot set worker rounding to nearest");
        }
        auto prepared = prepareMipChain(std::move(source), textureScale, stop);
        if (std::fesetenv(&original) != 0) {
            throw std::runtime_error("Cannot restore the worker floating-point environment");
        }
        return prepared;
    } catch (...) {
        if (std::fesetenv(&original) != 0) {
            throw std::runtime_error("Cannot restore the worker floating-point environment");
        }
        throw;
    }
}

struct DiligentTexture2D::Impl {
    Diligent::RefCntAutoPtr<Diligent::IRenderDevice> device;
    Diligent::RefCntAutoPtr<Diligent::ITexture> texture;
    Diligent::RefCntAutoPtr<Diligent::ITextureView> shaderResource;
    std::size_t gpuBytes = 0;
    double effectiveScale = 1.0;

    Impl(Diligent::IRenderDevice& renderDevice, const Image& image, bool generateMipmaps,
         double textureScale, const diligent_detail::PreparedRgbaMipChain* prepared = nullptr,
         diligent_detail::PreparedRgbaMipChain* disposablePrepared = nullptr)
        : device(&renderDevice) {
        diligent_detail::validateTextureScale(textureScale);
        validateRgbaImage(image);
        double uploadScale = textureScale;
        while (true) {
            TraceScope prepareTrace("render", "DiligentTexture2D.prepareRgbaUpload");
            Image scaledImage;
            const Image* baseImage = &image;
            const bool usePrepared = prepared && uploadScale == prepared->textureScale;
            if (usePrepared && prepared->scaledBase) {
                baseImage = &*prepared->scaledBase;
            } else if (!usePrepared && uploadScale != 1.0) {
                TraceScope scaleTrace("render", "DiligentTexture2D.scaleRgbaImage");
                if (!TextureLoader::scaleImage(image, uploadScale, scaledImage)) {
                    throw std::runtime_error("Failed to scale decoded Diligent texture");
                }
                baseImage = &scaledImage;
            }
            Diligent::TextureDesc desc;
            desc.Name = "OpenBus decoded RGBA texture";
            desc.Type = Diligent::RESOURCE_DIM_TEX_2D;
            desc.Width = static_cast<Diligent::Uint32>(baseImage->width);
            desc.Height = static_cast<Diligent::Uint32>(baseImage->height);
            std::vector<Image> generatedMipImages;
            const std::vector<Image>* mipImages = &generatedMipImages;
            if (generateMipmaps) {
                if (usePrepared) {
                    mipImages = &prepared->levels;
                } else {
                    generatedMipImages = generateRgbaMipLevels(*baseImage);
                }
            }
            desc.MipLevels = static_cast<Diligent::Uint32>(mipImages->size() + 1);
            desc.Format = Diligent::TEX_FORMAT_RGBA8_UNORM;
            desc.Usage = Diligent::USAGE_IMMUTABLE;
            desc.BindFlags = Diligent::BIND_SHADER_RESOURCE;

            std::vector<Diligent::TextureSubResData> subresources;
            subresources.reserve(mipImages->size() + 1);
            const auto appendSubresource = [&](const Image& mip) {
                Diligent::TextureSubResData subresource;
                subresource.pData = mip.rgba.data();
                subresource.Stride = static_cast<Diligent::Uint32>(mip.width) * 4;
                subresources.push_back(subresource);
            };
            appendSubresource(*baseImage);
            for (const Image& mip : *mipImages) {
                appendSubresource(mip);
            }
            Diligent::TextureData data;
            data.pSubResources = subresources.data();
            data.NumSubresources = static_cast<Diligent::Uint32>(subresources.size());
            prepareTrace.finish();
            {
                TraceScope createTrace("render", "DiligentTexture2D.createRgbaTexture");
#ifdef OPENBUS_TEXTURE_ALLOCATION_PROBE_HOOKS
                if (!textureAllocationProbeShouldFail(desc.Width, desc.Height)) {
#endif
                    renderDevice.CreateTexture(desc, &data, &texture);
#ifdef OPENBUS_TEXTURE_ALLOCATION_PROBE_HOOKS
                }
#endif
            }
            if (texture) {
                gpuBytes = baseImage->rgba.size();
                for (const Image& mip : *mipImages) {
                    gpuBytes += mip.rgba.size();
                }
                effectiveScale = uploadScale;
                break;
            }
            if (uploadScale <= 0.25) {
                throw DiligentTextureCreationError(
                    "Failed to create Diligent RGBA texture (" + std::to_string(baseImage->width) +
                    "x" + std::to_string(baseImage->height) + ", " +
                    std::to_string(mipImages->size() + 1) + " mip levels)");
            }
            const double reducedScale = std::max(0.25, uploadScale * 0.5);
            textureLog.Warning("Diligent RGBA texture allocation failed for " +
                               std::to_string(baseImage->width) + "x" +
                               std::to_string(baseImage->height) + " at scale " +
                               std::to_string(uploadScale) + "; retrying at scale " +
                               std::to_string(reducedScale));
            if (disposablePrepared) {
                disposablePrepared->scaledBase.reset();
                std::vector<Image>().swap(disposablePrepared->levels);
                prepared = nullptr;
                disposablePrepared = nullptr;
            }
            uploadScale = reducedScale;
        }
        shaderResource = texture->GetDefaultView(Diligent::TEXTURE_VIEW_SHADER_RESOURCE);
        if (!shaderResource) {
            throw std::runtime_error("Failed to create Diligent RGBA shader-resource view");
        }
    }

    Impl(Diligent::IRenderDevice& renderDevice, const CompressedDds& image, double textureScale)
        : device(&renderDevice) {
        using namespace Diligent;
        diligent_detail::validateTextureScale(textureScale);
        if (image.width <= 0 || image.height <= 0 || image.levels.empty() ||
            image.levels.size() > std::numeric_limits<Uint32>::max()) {
            throw std::invalid_argument(
                "Diligent compressed texture has invalid dimensions or mips");
        }

        Uint32 largestDimension = static_cast<Uint32>(std::max(image.width, image.height));
        std::size_t maximumMipLevels = 1;
        for (; largestDimension > 1; largestDimension >>= 1U) {
            ++maximumMipLevels;
        }
        if (image.levels.size() > maximumMipLevels) {
            throw std::invalid_argument("Diligent compressed texture has too many mip levels");
        }
        const std::size_t baseMip = preferredMipLevelForScale(textureScale, image.levels.size());
        const std::size_t mipCount = image.levels.size() - baseMip;

        std::vector<TextureSubResData> subresources;
        subresources.reserve(mipCount);
        std::size_t totalBytes = 0;
        for (std::size_t mip = baseMip; mip < image.levels.size(); ++mip) {
            const Uint32 width =
                std::max(1U, static_cast<Uint32>(image.width) >> static_cast<Uint32>(mip));
            const Uint32 height =
                std::max(1U, static_cast<Uint32>(image.height) >> static_cast<Uint32>(mip));
            const std::size_t blockColumns = (static_cast<std::size_t>(width) + 3U) / 4U;
            const std::size_t blockRows = (static_cast<std::size_t>(height) + 3U) / 4U;
            constexpr std::size_t bytesPerBlock = 16;
            if (blockColumns >
                std::numeric_limits<std::size_t>::max() / bytesPerBlock / blockRows) {
                throw std::length_error("Diligent compressed texture mip size overflow");
            }
            const std::size_t rowBytes = blockColumns * bytesPerBlock;
            const std::size_t levelBytes = rowBytes * blockRows;
            const auto& level = image.levels[mip];
            if (level.size() != levelBytes) {
                throw std::invalid_argument(
                    "Diligent BC3 mip data does not match its block dimensions");
            }
            if (levelBytes > MAX_TEXTURE_BUFFER_BYTES ||
                totalBytes > MAX_TEXTURE_BUFFER_BYTES - levelBytes ||
                rowBytes > std::numeric_limits<Uint32>::max()) {
                throw std::length_error("Diligent compressed texture exceeds the upload limit");
            }
            totalBytes += levelBytes;
            TextureSubResData subresource;
            subresource.pData = level.data();
            subresource.Stride = static_cast<Uint32>(rowBytes);
            subresources.push_back(subresource);
        }

        TextureDesc desc;
        desc.Name = "OpenBus BC3 compressed DDS texture";
        desc.Type = RESOURCE_DIM_TEX_2D;
        desc.Width = std::max(1U, static_cast<Uint32>(image.width) >> static_cast<Uint32>(baseMip));
        desc.Height =
            std::max(1U, static_cast<Uint32>(image.height) >> static_cast<Uint32>(baseMip));
        desc.MipLevels = static_cast<Uint32>(mipCount);
        desc.Format = TEX_FORMAT_BC3_UNORM;
        desc.Usage = USAGE_IMMUTABLE;
        desc.BindFlags = BIND_SHADER_RESOURCE;
        TextureData data;
        data.pSubResources = subresources.data();
        data.NumSubresources = static_cast<Uint32>(subresources.size());
        renderDevice.CreateTexture(desc, &data, &texture);
        if (!texture) {
            throw std::runtime_error("Failed to create Diligent BC3 texture");
        }
        shaderResource = texture->GetDefaultView(TEXTURE_VIEW_SHADER_RESOURCE);
        if (!shaderResource) {
            throw std::runtime_error("Failed to create Diligent BC3 shader-resource view");
        }
    }

    Impl(Diligent::IRenderDevice& renderDevice, const gli::texture& image, double textureScale)
        : device(&renderDevice) {
        using namespace Diligent;
        diligent_detail::validateTextureScale(textureScale);
        if (image.empty() || image.target() != gli::TARGET_2D || image.layers() != 1 ||
            image.faces() != 1 || image.levels() == 0 ||
            image.levels() > std::numeric_limits<Uint32>::max()) {
            throw std::invalid_argument(
                "Diligent compressed texture requires a non-array 2D texture");
        }

        TEXTURE_FORMAT format = TEX_FORMAT_UNKNOWN;
        const char* formatName = nullptr;
        bool expandDxt1Alpha = false;
        bool dxt1Srgb = false;
        switch (image.format()) {
        case gli::FORMAT_RGB_DXT1_UNORM_BLOCK8:
            format = TEX_FORMAT_BC1_UNORM;
            formatName = "BC1";
            break;
        case gli::FORMAT_RGB_DXT1_SRGB_BLOCK8:
            format = TEX_FORMAT_BC1_UNORM_SRGB;
            formatName = "BC1 sRGB";
            break;
        case gli::FORMAT_RGBA_DXT1_UNORM_BLOCK8:
            expandDxt1Alpha = true;
            formatName = "BC1 alpha";
            break;
        case gli::FORMAT_RGBA_DXT1_SRGB_BLOCK8:
            expandDxt1Alpha = true;
            dxt1Srgb = true;
            formatName = "BC1 alpha sRGB";
            break;
        case gli::FORMAT_RGBA_DXT3_UNORM_BLOCK16:
            format = TEX_FORMAT_BC2_UNORM;
            formatName = "BC2";
            break;
        case gli::FORMAT_RGBA_DXT3_SRGB_BLOCK16:
            format = TEX_FORMAT_BC2_UNORM_SRGB;
            formatName = "BC2 sRGB";
            break;
        case gli::FORMAT_RGBA_DXT5_UNORM_BLOCK16:
            format = TEX_FORMAT_BC3_UNORM;
            formatName = "BC3";
            break;
        case gli::FORMAT_RGBA_DXT5_SRGB_BLOCK16:
            format = TEX_FORMAT_BC3_UNORM_SRGB;
            formatName = "BC3 sRGB";
            break;
        case gli::FORMAT_R_ATI1N_UNORM_BLOCK8:
            format = TEX_FORMAT_BC4_UNORM;
            formatName = "BC4";
            break;
        case gli::FORMAT_R_ATI1N_SNORM_BLOCK8:
            format = TEX_FORMAT_BC4_SNORM;
            formatName = "BC4 signed";
            break;
        case gli::FORMAT_RG_ATI2N_UNORM_BLOCK16:
            format = TEX_FORMAT_BC5_UNORM;
            formatName = "BC5";
            break;
        case gli::FORMAT_RG_ATI2N_SNORM_BLOCK16:
            format = TEX_FORMAT_BC5_SNORM;
            formatName = "BC5 signed";
            break;
        case gli::FORMAT_RGB_BP_UFLOAT_BLOCK16:
            format = TEX_FORMAT_BC6H_UF16;
            formatName = "BC6H unsigned float";
            break;
        case gli::FORMAT_RGB_BP_SFLOAT_BLOCK16:
            format = TEX_FORMAT_BC6H_SF16;
            formatName = "BC6H signed float";
            break;
        case gli::FORMAT_RGBA_BP_UNORM_BLOCK16:
            format = TEX_FORMAT_BC7_UNORM;
            formatName = "BC7";
            break;
        case gli::FORMAT_RGBA_BP_SRGB_BLOCK16:
            format = TEX_FORMAT_BC7_UNORM_SRGB;
            formatName = "BC7 sRGB";
            break;
        default:
            throw std::invalid_argument("Diligent compressed texture format is not supported");
        }

        const auto dimensions = image.extent(0);
        if (dimensions.x <= 0 || dimensions.y <= 0 ||
            dimensions.x > std::numeric_limits<Uint32>::max() ||
            dimensions.y > std::numeric_limits<Uint32>::max()) {
            throw std::invalid_argument("Diligent compressed texture has invalid dimensions");
        }
        Uint32 largestDimension = static_cast<Uint32>(std::max(dimensions.x, dimensions.y));
        std::size_t maximumMipLevels = 1;
        for (; largestDimension > 1; largestDimension >>= 1U) {
            ++maximumMipLevels;
        }
        if (image.levels() > maximumMipLevels) {
            throw std::invalid_argument("Diligent compressed texture has too many mip levels");
        }
        const std::size_t baseMip = preferredMipLevelForScale(textureScale, image.levels());
        const std::size_t mipCount = image.levels() - baseMip;
        const auto baseDimensions = image.extent(baseMip);

        if (expandDxt1Alpha) {
            // Diligent's BC1 format maps to RGB-only Vulkan BC1, so expand DXT1 alpha to preserve
            // it.
            const gli::texture2d decoded =
                diligent_detail::decodeDxt1AlphaMipChain(image, dxt1Srgb);
            if (decoded.empty() || decoded.target() != gli::TARGET_2D ||
                decoded.levels() != image.levels() || decoded.extent(0).x != dimensions.x ||
                decoded.extent(0).y != dimensions.y) {
                throw std::runtime_error("Failed to decode Diligent BC1 alpha texture");
            }

            std::vector<TextureSubResData> subresources;
            subresources.reserve(decoded.levels() - baseMip);
            std::size_t totalBytes = 0;
            for (std::size_t mip = baseMip; mip < decoded.levels(); ++mip) {
                const auto extent = decoded.extent(mip);
                if (extent.x <= 0 || extent.y <= 0 ||
                    static_cast<std::size_t>(extent.x) >
                        std::numeric_limits<std::size_t>::max() / 4U) {
                    throw std::length_error("Diligent decoded BC1 mip dimensions overflow");
                }
                const std::size_t rowBytes = static_cast<std::size_t>(extent.x) * 4U;
                if (rowBytes > std::numeric_limits<std::size_t>::max() / extent.y) {
                    throw std::length_error("Diligent decoded BC1 mip size overflow");
                }
                const std::size_t levelBytes = rowBytes * extent.y;
                if (decoded.size(mip) != levelBytes || decoded.data(0, 0, mip) == nullptr) {
                    throw std::invalid_argument(
                        "Diligent decoded BC1 mip data does not match its dimensions");
                }
                if (levelBytes > MAX_TEXTURE_BUFFER_BYTES ||
                    totalBytes > MAX_TEXTURE_BUFFER_BYTES - levelBytes ||
                    rowBytes > std::numeric_limits<Uint32>::max()) {
                    throw std::length_error(
                        "Diligent decoded BC1 texture exceeds the upload limit");
                }
                totalBytes += levelBytes;
                TextureSubResData subresource;
                subresource.pData = decoded.data(0, 0, mip);
                subresource.Stride = static_cast<Uint32>(rowBytes);
                subresources.push_back(subresource);
            }

            TextureDesc desc;
            desc.Name = formatName;
            desc.Type = RESOURCE_DIM_TEX_2D;
            desc.Width = static_cast<Uint32>(baseDimensions.x);
            desc.Height = static_cast<Uint32>(baseDimensions.y);
            desc.MipLevels = static_cast<Uint32>(mipCount);
            desc.Format = dxt1Srgb ? TEX_FORMAT_RGBA8_UNORM_SRGB : TEX_FORMAT_RGBA8_UNORM;
            desc.Usage = USAGE_IMMUTABLE;
            desc.BindFlags = BIND_SHADER_RESOURCE;
            TextureData data;
            data.pSubResources = subresources.data();
            data.NumSubresources = static_cast<Uint32>(subresources.size());
            renderDevice.CreateTexture(desc, &data, &texture);
            if (!texture) {
                throw std::runtime_error(std::string("Failed to create Diligent ") + formatName +
                                         " texture");
            }
            shaderResource = texture->GetDefaultView(TEXTURE_VIEW_SHADER_RESOURCE);
            if (!shaderResource) {
                throw std::runtime_error(std::string("Failed to create Diligent ") + formatName +
                                         " shader-resource view");
            }
            return;
        }

        const auto blockExtent = gli::block_extent(image.format());
        const std::size_t bytesPerBlock = gli::block_size(image.format());
        if (blockExtent.x <= 0 || blockExtent.y <= 0 || bytesPerBlock == 0) {
            throw std::invalid_argument("Diligent compressed texture has invalid block metadata");
        }
        const std::size_t blockWidth = static_cast<std::size_t>(blockExtent.x);
        const std::size_t blockHeight = static_cast<std::size_t>(blockExtent.y);

        std::vector<TextureSubResData> subresources;
        subresources.reserve(mipCount);
        std::size_t totalBytes = 0;
        for (std::size_t mip = baseMip; mip < image.levels(); ++mip) {
            const auto extent = image.extent(mip);
            if (extent.x <= 0 || extent.y <= 0) {
                throw std::invalid_argument(
                    "Diligent compressed texture has invalid mip dimensions");
            }
            const std::size_t blockColumns =
                (static_cast<std::size_t>(extent.x) + blockWidth - 1) / blockWidth;
            const std::size_t blockRows =
                (static_cast<std::size_t>(extent.y) + blockHeight - 1) / blockHeight;
            if (blockColumns > std::numeric_limits<std::size_t>::max() / bytesPerBlock ||
                blockColumns * bytesPerBlock >
                    std::numeric_limits<std::size_t>::max() / blockRows) {
                throw std::length_error("Diligent compressed texture mip size overflow");
            }
            const std::size_t rowBytes = blockColumns * bytesPerBlock;
            const std::size_t levelBytes = rowBytes * blockRows;
            if (image.size(mip) != levelBytes || image.data(0, 0, mip) == nullptr) {
                throw std::invalid_argument(
                    "Diligent compressed texture mip data does not match its block dimensions");
            }
            if (levelBytes > MAX_TEXTURE_BUFFER_BYTES ||
                totalBytes > MAX_TEXTURE_BUFFER_BYTES - levelBytes ||
                rowBytes > std::numeric_limits<Uint32>::max()) {
                throw std::length_error("Diligent compressed texture exceeds the upload limit");
            }
            totalBytes += levelBytes;
            TextureSubResData subresource;
            subresource.pData = image.data(0, 0, mip);
            subresource.Stride = static_cast<Uint32>(rowBytes);
            subresources.push_back(subresource);
        }

        TextureDesc desc;
        desc.Name = formatName;
        desc.Type = RESOURCE_DIM_TEX_2D;
        desc.Width = static_cast<Uint32>(baseDimensions.x);
        desc.Height = static_cast<Uint32>(baseDimensions.y);
        desc.MipLevels = static_cast<Uint32>(mipCount);
        desc.Format = format;
        desc.Usage = USAGE_IMMUTABLE;
        desc.BindFlags = BIND_SHADER_RESOURCE;
        TextureData data;
        data.pSubResources = subresources.data();
        data.NumSubresources = static_cast<Uint32>(subresources.size());
        renderDevice.CreateTexture(desc, &data, &texture);
        if (!texture) {
            throw std::runtime_error(std::string("Failed to create Diligent ") + formatName +
                                     " compressed texture");
        }
        shaderResource = texture->GetDefaultView(TEXTURE_VIEW_SHADER_RESOURCE);
        if (!shaderResource) {
            throw std::runtime_error(std::string("Failed to create Diligent ") + formatName +
                                     " shader-resource view");
        }
    }
};

DiligentTexture2D::DiligentTexture2D(Diligent::IRenderDevice& device, const Image& image,
                                     bool generateMipmaps, double textureScale)
    : impl_(std::make_unique<Impl>(device, image, generateMipmaps, textureScale)) {}
DiligentTexture2D::DiligentTexture2D(Diligent::IRenderDevice& device,
                                     const diligent_detail::PreparedRgbaMipChain& prepared)
    : impl_(std::make_unique<Impl>(device, validatePreparedMipChain(prepared), true,
                                   prepared.textureScale, &prepared)) {}
DiligentTexture2D::DiligentTexture2D(Diligent::IRenderDevice& device,
                                     diligent_detail::PreparedRgbaMipChain&& prepared)
    : impl_(std::make_unique<Impl>(device, validatePreparedMipChain(prepared), true,
                                   prepared.textureScale, &prepared, &prepared)) {}
DiligentTexture2D::DiligentTexture2D(Diligent::IRenderDevice& device, const CompressedDds& image,
                                     double textureScale)
    : impl_(std::make_unique<Impl>(device, image, textureScale)) {}
DiligentTexture2D::DiligentTexture2D(Diligent::IRenderDevice& device, const gli::texture& image,
                                     double textureScale)
    : impl_(std::make_unique<Impl>(device, image, textureScale)) {}

std::unique_ptr<DiligentTexture2D> DiligentTexture2D::load(Diligent::IRenderDevice& device,
                                                           const std::filesystem::path& path,
                                                           bool generateMipmaps,
                                                           double textureScale) {
    TextureAsset asset;
    if (!loadTextureAsset(path, asset)) {
        throw std::runtime_error("Failed to load Diligent texture asset: " +
                                 openbus::pathToUtf8(path));
    }
    return upload(device, asset, path, generateMipmaps, textureScale);
}

std::unique_ptr<DiligentTexture2D> DiligentTexture2D::upload(Diligent::IRenderDevice& device,
                                                             const TextureAsset& asset,
                                                             const std::filesystem::path& path,
                                                             bool generateMipmaps,
                                                             double textureScale) {
    try {
        if (asset.compressedDds) {
            return std::make_unique<DiligentTexture2D>(device, *asset.compressedDds, textureScale);
        }
        if (asset.compressedTexture) {
            return std::make_unique<DiligentTexture2D>(device, *asset.compressedTexture,
                                                       textureScale);
        }
        if (asset.image.width <= 0 || asset.image.height <= 0 || asset.image.rgba.empty()) {
            throw std::runtime_error(
                "Texture loader returned no supported image data for Diligent");
        }
        return std::make_unique<DiligentTexture2D>(device, asset.image, generateMipmaps,
                                                   textureScale);
    } catch (const std::runtime_error& error) {
        throw std::runtime_error("Diligent texture asset " + openbus::pathToUtf8(path) + ": " +
                                 error.what());
    } catch (const std::logic_error& error) {
        throw std::logic_error("Diligent texture asset " + openbus::pathToUtf8(path) + ": " +
                               error.what());
    }
}

DiligentTexture2D::~DiligentTexture2D() = default;

Diligent::ITextureView& DiligentTexture2D::shaderResourceView() const {
    return *impl_->shaderResource;
}

std::size_t DiligentTexture2D::estimatedGpuBytes() const noexcept {
    return impl_->gpuBytes;
}

double DiligentTexture2D::effectiveTextureScale() const noexcept {
    return impl_->effectiveScale;
}

Diligent::IRenderDevice& DiligentTexture2D::owningDevice() const {
    return *impl_->device;
}

} // namespace openbus::rendering
