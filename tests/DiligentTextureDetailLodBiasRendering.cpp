#include "DiligentTextureDetailLodBiasRendering.h"

#include "app/vehicle/VehicleVisibility.h"
#include "render/ModelVertex.h"
#include "render/diligent/DiligentTexturedMesh.h"

#include <Common/interface/RefCntAutoPtr.hpp>
#include <Graphics/GraphicsEngine/interface/DeviceContext.h>
#include <Graphics/GraphicsEngine/interface/RenderDevice.h>
#include <Graphics/GraphicsEngine/interface/Texture.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

void verifyDiligentTextureDetailLodBiasRendering(Diligent::IRenderDevice& device,
                                                 Diligent::IDeviceContext& context) {
    using namespace Diligent;
    using namespace openbus::rendering;

    constexpr Uint32 targetSize = 64;
    constexpr Uint32 textureSize = 64;
    constexpr Uint32 mipCount = 7;
    const std::array<std::array<std::uint8_t, 4>, mipCount> mipColors = {{
        {255, 0, 0, 255},
        {0, 255, 0, 255},
        {0, 0, 255, 255},
        {255, 255, 0, 255},
        {255, 0, 255, 255},
        {0, 255, 255, 255},
        {255, 255, 255, 255},
    }};

    std::array<std::vector<std::uint8_t>, mipCount> mipPixels;
    std::array<TextureSubResData, mipCount> mipSubresources;
    for (Uint32 level = 0; level < mipCount; ++level) {
        const Uint32 width = std::max(1U, textureSize >> level);
        const Uint32 height = std::max(1U, textureSize >> level);
        auto& pixels = mipPixels[level];
        pixels.resize(static_cast<std::size_t>(width) * height * 4);
        for (std::size_t offset = 0; offset < pixels.size(); offset += 4) {
            std::copy(mipColors[level].begin(), mipColors[level].end(), pixels.begin() + offset);
        }
        mipSubresources[level].pData = pixels.data();
        mipSubresources[level].Stride = width * 4;
    }

    TextureDesc textureDesc;
    textureDesc.Name = "Texture-detail LOD bias mip fixture";
    textureDesc.Type = RESOURCE_DIM_TEX_2D;
    textureDesc.Width = textureSize;
    textureDesc.Height = textureSize;
    textureDesc.MipLevels = mipCount;
    textureDesc.Format = TEX_FORMAT_RGBA8_UNORM;
    textureDesc.BindFlags = BIND_SHADER_RESOURCE;
    textureDesc.Usage = USAGE_IMMUTABLE;
    TextureData textureData;
    textureData.pSubResources = mipSubresources.data();
    textureData.NumSubresources = mipCount;
    RefCntAutoPtr<ITexture> mipTexture;
    device.CreateTexture(textureDesc, &textureData, &mipTexture);
    if (!mipTexture) {
        throw std::runtime_error("Failed to create texture-detail mip fixture");
    }
    auto* const mipTextureView = mipTexture->GetDefaultView(TEXTURE_VIEW_SHADER_RESOURCE);
    if (mipTextureView == nullptr) {
        throw std::runtime_error("Texture-detail mip fixture has no shader-resource view");
    }

    TextureDesc targetDesc;
    targetDesc.Name = "Texture-detail LOD bias render target";
    targetDesc.Type = RESOURCE_DIM_TEX_2D;
    targetDesc.Width = targetSize;
    targetDesc.Height = targetSize;
    targetDesc.MipLevels = 1;
    targetDesc.Format = TEX_FORMAT_RGBA8_UNORM;
    targetDesc.BindFlags = BIND_RENDER_TARGET;
    RefCntAutoPtr<ITexture> target;
    device.CreateTexture(targetDesc, nullptr, &target);
    if (!target) {
        throw std::runtime_error("Failed to create texture-detail render target");
    }
    auto* targetView = target->GetDefaultView(TEXTURE_VIEW_RENDER_TARGET);
    if (targetView == nullptr) {
        throw std::runtime_error("Texture-detail render target has no render-target view");
    }

    TextureDesc stagingDesc = targetDesc;
    stagingDesc.Name = "Texture-detail LOD bias readback";
    stagingDesc.Usage = USAGE_STAGING;
    stagingDesc.BindFlags = BIND_NONE;
    stagingDesc.CPUAccessFlags = CPU_ACCESS_READ;
    RefCntAutoPtr<ITexture> staging;
    device.CreateTexture(stagingDesc, nullptr, &staging);
    if (!staging) {
        throw std::runtime_error("Failed to create texture-detail readback texture");
    }

    const std::array<ModelVertex, 6> vertices = {{
        {-0.125F, -0.125F, 0.5F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F},
        {0.125F, -0.125F, 0.5F, 1.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F},
        {0.125F, 0.125F, 0.5F, 1.0F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F},
        {-0.125F, -0.125F, 0.5F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F},
        {0.125F, 0.125F, 0.5F, 1.0F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F},
        {-0.125F, 0.125F, 0.5F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F},
    }};
    const DiligentTexturedMesh mesh(device, vertices);
    DiligentTexturedMeshRenderer renderer(device, TEX_FORMAT_RGBA8_UNORM, TEX_FORMAT_UNKNOWN);
    const Matrix4 identity = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    const float clear[] = {0, 0, 0, 1};

    const auto samplePixel = [&](ITextureView& texture, const DiligentMaterialState& material,
                                 Uint32 column) {
        context.SetRenderTargets(1, &targetView, nullptr,
                                 RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
        const Viewport viewport{
            0.0F, 0.0F, static_cast<float>(targetSize), static_cast<float>(targetSize), 0.0F, 1.0F};
        context.SetViewports(1, &viewport, targetSize, targetSize);
        context.ClearRenderTarget(targetView, clear, RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
        renderer.draw(context, mesh, texture, identity, material);

        CopyTextureAttribs copy;
        copy.pSrcTexture = target;
        copy.SrcTextureTransitionMode = RESOURCE_STATE_TRANSITION_MODE_TRANSITION;
        copy.pDstTexture = staging;
        copy.DstTextureTransitionMode = RESOURCE_STATE_TRANSITION_MODE_TRANSITION;
        context.CopyTexture(copy);
        context.WaitForIdle();

        MappedTextureSubresource mapped;
        context.MapTextureSubresource(staging, 0, 0, MAP_READ, MAP_FLAG_NONE, nullptr, mapped);
        if (mapped.pData == nullptr) {
            throw std::runtime_error("Failed to map texture-detail readback");
        }
        const auto* const pixel = static_cast<const std::uint8_t*>(mapped.pData) +
                                  (targetSize / 2) * mapped.Stride + column * 4;
        const std::array<std::uint8_t, 4> color = {pixel[0], pixel[1], pixel[2], pixel[3]};
        context.UnmapTextureSubresource(staging, 0, 0);
        return color;
    };
    const auto sampleCenter = [&](float lodBias) {
        DiligentMaterialState material;
        material.nearestBaseTexture = true;
        material.textureDetailLodBias = lodBias;
        return samplePixel(*mipTextureView, material, targetSize / 2);
    };

    const auto finerMip = sampleCenter(openbus::app::vehicle::vehicleTextureDetailLodBias(0.5));
    const auto coarserMip = sampleCenter(openbus::app::vehicle::vehicleTextureDetailLodBias(2.0));
    if (!(finerMip[2] > finerMip[0] && finerMip[2] > finerMip[1])) {
        throw std::runtime_error("Negative texture-detail bias sampled RGB " +
                                 std::to_string(finerMip[0]) + "," + std::to_string(finerMip[1]) +
                                 "," + std::to_string(finerMip[2]));
    }
    if (!(coarserMip[0] > coarserMip[1] && coarserMip[2] > coarserMip[1])) {
        throw std::runtime_error(
            "Positive texture-detail bias sampled RGB " + std::to_string(coarserMip[0]) + "," +
            std::to_string(coarserMip[1]) + "," + std::to_string(coarserMip[2]));
    }

    // Planar surface projection replaces mesh UVs: a zero U scale pins the mesh UV to the left
    // (red) texel, while u = 4x + 0.5 spans the quad from the red to the green texel.
    const std::array<std::uint8_t, 8> splitPixels = {255, 0, 0, 255, 0, 255, 0, 255};
    TextureDesc splitDesc;
    splitDesc.Name = "Surface projection fixture";
    splitDesc.Type = RESOURCE_DIM_TEX_2D;
    splitDesc.Width = 2;
    splitDesc.Height = 1;
    splitDesc.MipLevels = 1;
    splitDesc.Format = TEX_FORMAT_RGBA8_UNORM;
    splitDesc.BindFlags = BIND_SHADER_RESOURCE;
    splitDesc.Usage = USAGE_IMMUTABLE;
    TextureSubResData splitSubresource;
    splitSubresource.pData = splitPixels.data();
    splitSubresource.Stride = 8;
    TextureData splitData;
    splitData.pSubResources = &splitSubresource;
    splitData.NumSubresources = 1;
    RefCntAutoPtr<ITexture> splitTexture;
    device.CreateTexture(splitDesc, &splitData, &splitTexture);
    if (!splitTexture) {
        throw std::runtime_error("Failed to create surface projection fixture");
    }
    auto* const splitView = splitTexture->GetDefaultView(TEXTURE_VIEW_SHADER_RESOURCE);
    DiligentMaterialState projected;
    projected.nearestBaseTexture = true;
    projected.addressU = TextureAddressMode::Clamp;
    projected.addressV = TextureAddressMode::Clamp;
    projected.textureScale = {0.0F, 1.0F};
    const auto unprojectedRight = samplePixel(*splitView, projected, targetSize / 2 + 2);
    projected.surfaceProjectionEnabled = true;
    projected.surfaceProjectionObject = {{{4.0F, 0.0F, 0.0F, 0.5F}, {0.0F, 0.0F, 0.0F, 0.5F}}};
    const auto left = samplePixel(*splitView, projected, targetSize / 2 - 3);
    const auto right = samplePixel(*splitView, projected, targetSize / 2 + 2);
    if (!(unprojectedRight[0] > unprojectedRight[1])) {
        throw std::runtime_error("Surface projection fixture did not sample its mesh UV");
    }
    if (!(left[0] > left[1] && right[1] > right[0])) {
        throw std::runtime_error("Surface projection sampled left RGB " + std::to_string(left[0]) +
                                 "," + std::to_string(left[1]) + " and right RGB " +
                                 std::to_string(right[0]) + "," + std::to_string(right[1]));
    }
}
