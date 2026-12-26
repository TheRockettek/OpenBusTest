#include "map/MapConfigLoader.h"
#include "render/diligent/DiligentMapTileSet.h"

#define GLFW_INCLUDE_NONE
#if defined(_WIN32)
#define GLFW_EXPOSE_NATIVE_WIN32
#elif defined(__linux__)
#define GLFW_EXPOSE_NATIVE_X11
#endif
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>
#if defined(__linux__)
#undef Bool
#undef False
#undef None
#undef Status
#undef True
#endif
#include <vulkan/vulkan.h>

#include <Common/interface/RefCntAutoPtr.hpp>
#include <Graphics/GraphicsEngine/interface/PipelineState.h>
#include <Graphics/GraphicsEngine/interface/RenderDevice.h>
#include <Graphics/GraphicsEngine/interface/Shader.h>
#include <Graphics/GraphicsEngine/interface/SwapChain.h>
#include <Graphics/GraphicsEngineVulkan/interface/CommandQueueVk.h>
#include <Graphics/GraphicsEngineVulkan/interface/DeviceContextVk.h>
#include <Graphics/GraphicsEngineVulkan/interface/EngineFactoryVk.h>
#include <Graphics/GraphicsEngineVulkan/interface/RenderDeviceVk.h>
#include <Graphics/GraphicsEngineVulkan/interface/TextureVk.h>
#include <imgui.h>

#include "app/render/DiligentImGuiLayer.h"
#include "render/diligent/DiligentVulkanFrame.h"
#include "render/diligent/DiligentColorPresent.h"
#include "render/diligent/DiligentMapTileAsset.h"
#include "render/diligent/DiligentSceneFrame.h"
#include "render/diligent/DiligentMotionRenderTargets.h"
#include "render/diligent/DiligentTexture2D.h"
#include "ProbeTempDirectory.h"
#include "DiligentPrimitiveRendering.h"
#include "DiligentColorPresent.h"
#include "DiligentImGuiRendering.h"
#include "DiligentMotionDataRendering.h"
#include "DiligentTexturedMeshRendering.h"

#include <atomic>
#include <array>
#include <chrono>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <span>
#include <stdexcept>
#include <string_view>
#include <thread>

#include "app/window/DiligentWindowBridge.h"

namespace {

std::atomic<unsigned int> diligentErrors{0};

void DILIGENT_CALL_TYPE reportDiligentMessage(Diligent::DEBUG_MESSAGE_SEVERITY severity,
                                              const Diligent::Char* message,
                                              const Diligent::Char* function,
                                              const Diligent::Char* file, int line) {
    if (severity >= Diligent::DEBUG_MESSAGE_SEVERITY_ERROR) {
        ++diligentErrors;
    }
    if (severity >= Diligent::DEBUG_MESSAGE_SEVERITY_WARNING) {
        std::cerr << "Diligent "
                  << (severity >= Diligent::DEBUG_MESSAGE_SEVERITY_ERROR ? "error" : "warning")
                  << ": " << (message != nullptr ? message : "(no message)");
        if (function != nullptr) {
            std::cerr << " [" << function;
            if (file != nullptr) {
                std::cerr << ", " << file << ':' << line;
            }
            std::cerr << ']';
        }
        std::cerr << '\n';
    }
}

constexpr char kVertexShader[] = R"(
struct VertexOutput
{
    float4 Position : SV_POSITION;
    float3 Color : COLOR0;
};

void main(uint VertexId : SV_VertexID, out VertexOutput Output)
{
    float2 Positions[3] = {
        float2(-0.65, -0.55),
        float2( 0.00,  0.65),
        float2( 0.65, -0.55)
    };
    float3 Colors[3] = {
        float3(1.0, 0.1, 0.1),
        float3(0.1, 1.0, 0.1),
        float3(0.1, 0.2, 1.0)
    };

    Output.Position = float4(Positions[VertexId], 0.0, 1.0);
    Output.Color = Colors[VertexId];
}
)";

constexpr char kPixelShader[] = R"(
struct PixelInput
{
    float4 Position : SV_POSITION;
    float3 Color : COLOR0;
};

float4 main(PixelInput Input) : SV_TARGET
{
    return float4(Input.Color, 1.0);
}
)";

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

Diligent::RefCntAutoPtr<Diligent::IShader> createShader(Diligent::IRenderDevice* device,
                                                        Diligent::SHADER_TYPE type,
                                                        const char* name, const char* source) {
    Diligent::ShaderCreateInfo createInfo;
    createInfo.SourceLanguage = Diligent::SHADER_SOURCE_LANGUAGE_HLSL;
    createInfo.Desc.ShaderType = type;
    createInfo.Desc.Name = name;
    createInfo.EntryPoint = "main";
    createInfo.Source = source;

    Diligent::RefCntAutoPtr<Diligent::IShader> shader;
    device->CreateShader(createInfo, &shader);
    require(static_cast<bool>(shader), "Diligent failed to compile a probe shader.");
    return shader;
}

Diligent::RefCntAutoPtr<Diligent::IPipelineState>
createPipeline(Diligent::IRenderDevice* device, Diligent::TEXTURE_FORMAT colorFormat) {
    auto vertexShader =
        createShader(device, Diligent::SHADER_TYPE_VERTEX, "Probe triangle VS", kVertexShader);
    auto pixelShader =
        createShader(device, Diligent::SHADER_TYPE_PIXEL, "Probe triangle PS", kPixelShader);

    Diligent::GraphicsPipelineStateCreateInfo createInfo;
    createInfo.PSODesc.Name = "Diligent Vulkan interop probe";
    createInfo.PSODesc.PipelineType = Diligent::PIPELINE_TYPE_GRAPHICS;
    createInfo.GraphicsPipeline.NumRenderTargets = 1;
    createInfo.GraphicsPipeline.RTVFormats[0] = colorFormat;
    createInfo.GraphicsPipeline.PrimitiveTopology = Diligent::PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    createInfo.GraphicsPipeline.RasterizerDesc.CullMode = Diligent::CULL_MODE_NONE;
    createInfo.GraphicsPipeline.DepthStencilDesc.DepthEnable = Diligent::False;
    createInfo.pVS = vertexShader;
    createInfo.pPS = pixelShader;

    Diligent::RefCntAutoPtr<Diligent::IPipelineState> pipeline;
    device->CreateGraphicsPipelineState(createInfo, &pipeline);
    require(static_cast<bool>(pipeline), "Diligent failed to create the triangle pipeline.");
    return pipeline;
}

void drawTriangle(Diligent::IDeviceContext* context, Diligent::IPipelineState* pipeline,
                  Diligent::ITextureView* renderTarget) {
    context->SetRenderTargets(1, &renderTarget, nullptr,
                              Diligent::RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
    const auto& desc = renderTarget->GetTexture()->GetDesc();
    const Diligent::Viewport viewport{0.0F, 0.0F, static_cast<float>(desc.Width),
                                      static_cast<float>(desc.Height), 0.0F, 1.0F};
    context->SetViewports(1, &viewport, desc.Width, desc.Height);
    const float clearColor[] = {0.04f, 0.04f, 0.06f, 1.0f};
    context->ClearRenderTarget(renderTarget, clearColor,
                               Diligent::RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
    context->SetPipelineState(pipeline);

    Diligent::DrawAttribs drawAttributes;
    drawAttributes.NumVertices = 3;
    context->Draw(drawAttributes);
}

void verifyDiligentMapTileWindowCache(Diligent::IRenderDevice& device) {
    using namespace openbus::rendering;

    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("openbus_diligent_tile_cache", false);
    struct DirectoryCleanup {
        std::filesystem::path path;
        ~DirectoryCleanup() {
            openbus::probe::removeProbeDirectory(path);
        }
    } cleanup{root};
    const std::array<std::uint8_t, 20> terrainBytes = {
        1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    {
        std::ofstream output(root / "tile.terrain", std::ios::binary);
        output.write(reinterpret_cast<const char*>(terrainBytes.data()),
                     static_cast<std::streamsize>(terrainBytes.size()));
        require(static_cast<bool>(output), "Failed to write Diligent tile-cache terrain fixture");
    }
    std::array<std::uint8_t, 22> textureBytes = {};
    textureBytes[2] = 2;
    textureBytes[12] = 1;
    textureBytes[14] = 1;
    textureBytes[16] = 32;
    textureBytes[17] = 0x20;
    textureBytes[18] = 255;
    textureBytes[19] = 255;
    textureBytes[20] = 255;
    textureBytes[21] = 255;
    {
        std::ofstream output(root / "tile.tga", std::ios::binary);
        output.write(reinterpret_cast<const char*>(textureBytes.data()),
                     static_cast<std::streamsize>(textureBytes.size()));
        require(static_cast<bool>(output), "Failed to write Diligent tile-cache texture fixture");
    }

    openbus::map::MapDefinition map;
    map.rootPath = root;
    map.groundTextures.push_back({"tile.tga", "", {}});
    for (int tileX = 7; tileX <= 12; ++tileX) {
        openbus::map::MapTileReference tile;
        tile.x = tileX;
        tile.y = -2;
        tile.terrainPath = root / "tile.terrain";
        tile.hasTerrainFile = true;
        map.tiles.push_back(tile);
    }

    DiligentMapTileSet tileSet(device, map.coordinates);
    require(tileSet.requestTerrainWindow(map, 2101.0, -599.0, 5, root, 0) == 4,
            "Diligent map tile cache probe did not schedule its terrain window");
    std::size_t totalPublished = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (tileSet.tileCount() < map.tiles.size() &&
           std::chrono::steady_clock::now() < deadline) {
        const std::size_t publishedThisFrame = tileSet.publishReadyTerrainTiles(1);
        require(publishedThisFrame <= 1,
                "Diligent map terrain publication exceeded its per-frame budget");
        totalPublished += publishedThisFrame;
        if (tileSet.tileCount() < map.tiles.size()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    require(tileSet.tileCount() == map.tiles.size() && totalPublished == map.tiles.size(),
            "Diligent map tile cache probe did not publish its prepared terrain window");
    require(tileSet.updateTerrainWindow(map, 2101.0, -599.0, 0, root, 0) == 0 &&
                tileSet.removeInactiveTiles(1, 1) == 1 && tileSet.tileCount() == 5,
            "Diligent map tile cache did not enforce incremental bounded eviction");
    while (tileSet.tileCount() > 2) {
        require(tileSet.removeInactiveTiles() <= 1,
                "Diligent map tile retirement exceeded its per-call budget");
    }
    require(tileSet.tileCount() == 2,
            "Diligent map tile cache did not preserve the one-tile margin");
    require(tileSet.updateTerrainWindow(map, 2401.0, -599.0, 0, root, 0) == 0 &&
                tileSet.tileCount() == 2 && tileSet.activeTiles().size() == 1 &&
                tileSet.activeTiles().front()->tileX() == 8,
            "Diligent map tile cache did not reuse a recently traversed tile after reversal");

    DiligentMapTileSet staleTileSet(device, map.coordinates);
    require(staleTileSet.requestTerrainWindow(map, 2101.0, -599.0, 0, root, 0) == 1 &&
                staleTileSet.requestTerrainWindow(map, 3601.0, -599.0, 0, root, 0) == 1,
            "Diligent map tile cache probe did not schedule and supersede its stale window");
    const auto staleDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    std::size_t staleWindowPublished = 0;
    while (!staleTileSet.terrainWindowReady() &&
           std::chrono::steady_clock::now() < staleDeadline) {
        const std::size_t publishedThisFrame = staleTileSet.publishReadyTerrainTiles(1);
        require(publishedThisFrame <= 1,
                "Diligent stale-window publication exceeded its per-frame budget");
        staleWindowPublished += publishedThisFrame;
        if (!staleTileSet.terrainWindowReady()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    for (int attempt = 0; attempt < 100; ++attempt) {
        require(staleTileSet.publishReadyTerrainTiles(1) <= 1 &&
                    staleTileSet.tileCount() == 1 &&
                    staleTileSet.activeTiles().size() == 1 &&
                    staleTileSet.activeTiles().front()->tileX() == 12,
                "A stale asynchronous result replaced the current Diligent tile window");
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    require(staleTileSet.terrainWindowReady() && staleWindowPublished == 1,
            "Diligent map tile cache probe did not publish only the superseding window");

    // HK West Kowloon includes .map.0.dds masks. Exercise the actual async
    // preparation/upload path with both a single layer and an ordered overlay.
    auto maskedMap = map;
    maskedMap.tiles.resize(1);
    maskedMap.tiles[0].groundTextureSidecars = {{"0", root / "tile.tga"}};
    for (std::size_t textureCount : {1U, 2U}) {
        if (textureCount == 2) {
            maskedMap.groundTextures.push_back({"tile.tga", "", {"0", "3", "1"}});
            // Deliberately reverse discovery order; preparation must sort by index.
            maskedMap.tiles[0].groundTextureSidecars.insert(
                maskedMap.tiles[0].groundTextureSidecars.begin(), {"1", root / "tile.tga"});
            // The terminal alias must lose to explicit index 1 even when seen first.
            // Neither ignored file exists, so accidental uploads fail the probe.
            maskedMap.tiles[0].groundTextureSidecars.insert(
                maskedMap.tiles[0].groundTextureSidecars.begin(), {"2", root / "unused-alias.tga"});
            maskedMap.tiles[0].groundTextureSidecars.push_back({"3", root / "orphaned-mask.tga"});
        }
        DiligentMapTileSet maskedTileSet(device, maskedMap.coordinates);
        require(maskedTileSet.requestTerrainWindow(maskedMap, 2101.0, -599.0, 0, root,
                                                    textureCount - 1) == 1,
                "Zero-index terrain mask did not schedule");
        const auto maskDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!maskedTileSet.terrainWindowReady() &&
               std::chrono::steady_clock::now() < maskDeadline) {
            maskedTileSet.publishReadyTerrainTiles();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        require(maskedTileSet.terrainWindowReady() && maskedTileSet.activeTiles().size() == 1,
                "Zero-index terrain mask failed asynchronous publication");
        const auto layers = maskedTileSet.activeTiles().front()->terrainLayers();
        require(layers.size() == textureCount + 1 && layers[1].transMapTexture != nullptr &&
                    layers[1].material.textureScale[0] == 1.0F &&
                    layers[1].material.alphaMode == DiligentAlphaMode::Blend &&
                    layers[1].material.flipTransmapY && !layers[1].material.depthWrite,
                "Zero-index terrain mask did not retain its first ground texture and blend state");
        if (textureCount == 2) {
            require(layers[0].material.textureScale[0] == 3.0F &&
                        layers[2].material.textureScale[0] == 3.0F &&
                        layers[2].transMapTexture != nullptr,
                    "Terrain masks lost index order or changed the selected base texture");
        }
    }
}

void runProbe(GLFWwindow* window, const std::filesystem::path* meshPath, bool mapTileCacheOnly,
              bool vehicleRenderingOnly, const std::filesystem::path& mapDirectory = {},
              const std::filesystem::path& omsiRoot = {}) {
    using namespace Diligent;

    IEngineFactoryVk* factory = GetEngineFactoryVk();
    require(factory != nullptr, "Diligent Vulkan engine factory is unavailable.");
    factory->SetMessageCallback(reportDiligentMessage);

    const auto windowConfiguration =
        openbus::app::makeDiligentWindowConfiguration(*window, 320, 240);
    const auto& swapChainDesc = windowConfiguration.swapChainDesc;
    openbus::rendering::DiligentVulkanFrame frame(windowConfiguration.nativeWindow,
                                                  swapChainDesc);
    openbus::rendering::RendererFramePresenter& presenter = frame;
    IRenderDevice& device = frame.device();
    IDeviceContext& context = frame.immediateContext();

    glfwSetWindowSize(window, 256, 192);
    glfwPollEvents();
    int resizedWidth = 0;
    int resizedHeight = 0;
    glfwGetFramebufferSize(window, &resizedWidth, &resizedHeight);
    require(resizedWidth > 0 && resizedHeight > 0,
            "GLFW reported an invalid framebuffer size after resizing");
    presenter.resize(static_cast<Uint32>(resizedWidth), static_cast<Uint32>(resizedHeight));
    require(frame.swapChain().GetDesc().Width == static_cast<Uint32>(resizedWidth) &&
                frame.swapChain().GetDesc().Height == static_cast<Uint32>(resizedHeight),
            "Diligent Vulkan frame did not resize its swap chain");
    glfwSetWindowSize(window, static_cast<int>(swapChainDesc.Width),
                      static_cast<int>(swapChainDesc.Height));
    glfwPollEvents();
    presenter.resize(swapChainDesc.Width, swapChainDesc.Height);
    presenter.resize(0, swapChainDesc.Height);
    require(presenter.isSuspended(), "Diligent Vulkan frame did not suspend at zero width");
    bool backBufferUnavailable = false;
    try {
        static_cast<void>(frame.backBufferRenderTarget());
    } catch (const std::logic_error&) {
        backBufferUnavailable = true;
    }
    require(backBufferUnavailable,
            "Diligent Vulkan frame exposed the back buffer while suspended");
    presenter.present();
    presenter.resize(swapChainDesc.Width, swapChainDesc.Height);
    require(!presenter.isSuspended(),
            "Diligent Vulkan frame did not resume after a nonzero resize");

    if (!mapDirectory.empty()) {
        const auto map = openbus::map::loadMapDefinition(mapDirectory);
        openbus::rendering::DiligentMapTileSet tiles(device, map.coordinates);
        std::size_t loaded = 0;
        for (const auto& tile : map.tiles) {
            if (!tile.hasTerrainFile) {
                continue;
            }
            tiles.addTerrainTileFromFiles(map, tile, omsiRoot, 0);
            tiles.removeTile(tile.x, tile.y);
            ++loaded;
            // Bound deferred GPU resource retirement during a whole-map scan.
            if (loaded % 16 == 0) {
                frame.waitForIdle();
            }
        }
        require(loaded > 0, "Installed map has no terrain tiles to test");
        frame.waitForIdle();
        std::cout << "Installed map terrain loaded: " << mapDirectory.filename().string()
                  << " tiles=" << loaded << '\n';
        return;
    }
    if (mapTileCacheOnly) {
        verifyDiligentMapTileWindowCache(device);
        frame.waitForIdle();
        return;
    }
    if (vehicleRenderingOnly) {
        verifyDiligentTexturedMeshRendering(device, context, true);
        frame.waitForIdle();
        return;
    }

    verifyDiligentPrimitiveRendering(device, context, meshPath);
    verifyDiligentTexturedMeshRendering(device, context);
    verifyDiligentMotionDataRendering(device, context);
    verifyDiligentColorPresent(device, context);
    verifyDiligentImGuiRendering(device, context);

    const TEXTURE_FORMAT colorFormat = frame.swapChain().GetDesc().ColorBufferFormat;
    TextureDesc textureDesc;
    textureDesc.Name = "Diligent POC offscreen color target";
    textureDesc.Type = RESOURCE_DIM_TEX_2D;
    textureDesc.Width = swapChainDesc.Width;
    textureDesc.Height = swapChainDesc.Height;
    textureDesc.MipLevels = 1;
    textureDesc.Format = colorFormat;
    textureDesc.BindFlags = BIND_RENDER_TARGET | BIND_SHADER_RESOURCE;

    ITexture* rawOffscreen = nullptr;
    device.CreateTexture(textureDesc, nullptr, &rawOffscreen);
    RefCntAutoPtr<ITexture> offscreen;
    offscreen.Attach(rawOffscreen);
    require(static_cast<bool>(offscreen), "Diligent failed to create the offscreen color target.");

    ITextureView* offscreenRtv = offscreen->GetDefaultView(TEXTURE_VIEW_RENDER_TARGET);
    require(offscreenRtv != nullptr, "Diligent failed to create the offscreen render-target view.");
    auto pipeline = createPipeline(&device, colorFormat);

    RefCntAutoPtr<IRenderDeviceVk> vkDevice{&device, IID_RenderDeviceVk};
    RefCntAutoPtr<IDeviceContextVk> vkContext{&context, IID_DeviceContextVk};
    RefCntAutoPtr<ITextureVk> vkOffscreen{offscreen.RawPtr(), IID_TextureVk};
    require(vkDevice && vkContext && vkOffscreen,
            "Diligent Vulkan native interfaces are unavailable.");

    const VkDevice nativeDevice = vkDevice->GetVkDevice();
    const VkCommandBuffer nativeCommandBuffer = vkContext->GetVkCommandBuffer();
    const VkImage nativeImage = vkOffscreen->GetVkImage();
    require(nativeDevice != VK_NULL_HANDLE, "Diligent returned a null Vulkan device.");
    require(nativeCommandBuffer != VK_NULL_HANDLE,
            "Diligent returned a null Vulkan command buffer.");
    require(nativeImage != VK_NULL_HANDLE, "Diligent returned a null Vulkan image.");

    VkQueue nativeQueue = VK_NULL_HANDLE;
    ICommandQueue* commandQueue = context.LockCommandQueue();
    if (commandQueue != nullptr) {
        {
            RefCntAutoPtr<ICommandQueueVk> vkQueue{commandQueue, IID_CommandQueueVk};
            if (vkQueue) {
                nativeQueue = vkQueue->GetVkQueue();
            }
        }
        context.UnlockCommandQueue();
    }
    require(nativeQueue != VK_NULL_HANDLE, "Diligent returned a null Vulkan queue.");

    drawTriangle(&context, pipeline, offscreenRtv);
    vkContext->TransitionImageLayout(offscreen, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    require(vkOffscreen->GetLayout() == VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
            "Diligent did not track the offscreen Vulkan image layout handoff.");

    openbus::rendering::DiligentColorPresent presentColor(device, colorFormat);
    auto* offscreenSrv = offscreen->GetDefaultView(TEXTURE_VIEW_SHADER_RESOURCE);
    require(offscreenSrv != nullptr, "Diligent offscreen shader-resource view is missing.");
    presentColor.draw(context, *offscreenSrv, frame.backBufferRenderTarget());
    ImGuiContext* previousGuiContext = ImGui::GetCurrentContext();
    bool invalidGuiFormatRejected = false;
    try {
        DiligentImGuiLayer invalidGui(*window, device, TEX_FORMAT_UNKNOWN);
    } catch (const std::invalid_argument&) {
        invalidGuiFormatRejected = true;
    }
    require(invalidGuiFormatRejected && ImGui::GetCurrentContext() == previousGuiContext,
            "Diligent ImGui initialization did not clean up after failure");
    DiligentImGuiLayer gui(*window, device, colorFormat);
    gui.rebuildFontTexture();
    openbus::rendering::    DiligentTexture2D guiTexture(
        device, openbus::rendering::Image{1, 1, {255, 255, 255, 255}});
    const ImTextureID guiTextureId = gui.registerTexture(guiTexture.shaderResourceView());

    constexpr openbus::rendering::Matrix4 identityMatrix = {
        1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
    };
    openbus::rendering::DiligentSceneFrame sceneFrame(
        device, swapChainDesc.Width / 2, swapChainDesc.Height / 2, colorFormat, true);
    openbus::rendering::MotionHistory motionHistory;
    openbus::map::MapTerrainMesh preparedTerrain;
    preparedTerrain.vertices = {
        {-0.65F, -0.55F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F},
        {0.65F, -0.55F, 0.0F, 1.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F},
        {0.0F, 0.65F, 0.0F, 0.5F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F},
    };
    preparedTerrain.indices = {0, 1, 2};
    auto preparedTerrainTexture =
        std::make_shared<openbus::rendering::Image>(
            openbus::rendering::Image{1, 1, {220, 180, 120, 255}});
    openbus::rendering::DiligentMapTileAsset mapTile(
        device, 0, 0, &preparedTerrain, preparedTerrainTexture, nullptr, {}, {});
    const auto renderFrame = [&](std::uint64_t frameId, double timestampSeconds,
                                 Uint32 renderWidth, Uint32 renderHeight,
                                 openbus::rendering::DiligentColorFilter filter,
                                 bool expectedHistoryValidity,
                                 openbus::rendering::DiligentDebugView debugView) {
        motionHistory.beginFrame(frameId, timestampSeconds, static_cast<int>(renderWidth),
                                 static_cast<int>(renderHeight), identityMatrix, identityMatrix,
                                 static_cast<int>(swapChainDesc.Width),
                                 static_cast<int>(swapChainDesc.Height));
        sceneFrame.beginScene(context, motionHistory.frame());
        require(sceneFrame.frameData().historyValid == expectedHistoryValidity,
                "Diligent scene frame did not preserve the expected temporal history state");
        require(mapTile.terrain() != nullptr &&
                    mapTile.terrain()->draw(sceneFrame.meshes(), context,
                                            guiTexture.shaderResourceView(), identityMatrix),
                "Diligent prepared map terrain did not submit through the scene frame");
        sceneFrame.finishScene(context, frame.backBufferRenderTarget(), filter, debugView);
        gui.beginFrame(false);
        require((ImGui::GetIO().ConfigFlags & ImGuiConfigFlags_NoMouseCursorChange) != 0,
                "Diligent ImGui layer did not preserve cursor policy");
        ImGui::GetForegroundDrawList()->AddText({8.0F, 8.0F}, IM_COL32_WHITE, "Diligent UI");
        ImGui::GetForegroundDrawList()->AddImage(guiTextureId, {8.0F, 24.0F}, {16.0F, 32.0F});
        gui.render(context, frame.backBufferRenderTarget());
        frame.present();
        sceneFrame.completeFrame();
        motionHistory.completeFrame();
    };

    frame.setVerticalSync(false);
    renderFrame(1, 1.0, swapChainDesc.Width / 2, swapChainDesc.Height / 2,
                openbus::rendering::DiligentColorFilter::Smaa, false,
                openbus::rendering::DiligentDebugView::None);
    renderFrame(2, 1.016, swapChainDesc.Width / 2, swapChainDesc.Height / 2,
                openbus::rendering::DiligentColorFilter::None, true,
                openbus::rendering::DiligentDebugView::None);
    sceneFrame.resize(context, swapChainDesc.Width / 3, swapChainDesc.Height / 3);
    renderFrame(3, 1.032, swapChainDesc.Width / 3, swapChainDesc.Height / 3,
                openbus::rendering::DiligentColorFilter::Fxaa, false,
                openbus::rendering::DiligentDebugView::None);
    renderFrame(4, 1.048, swapChainDesc.Width / 3, swapChainDesc.Height / 3,
                openbus::rendering::DiligentColorFilter::None, true,
                openbus::rendering::DiligentDebugView::MotionValidity);
    renderFrame(5, 1.064, swapChainDesc.Width / 3, swapChainDesc.Height / 3,
                openbus::rendering::DiligentColorFilter::None, true,
                openbus::rendering::DiligentDebugView::LinearDepth);
    frame.waitForIdle();
    gui.unregisterTexture(guiTextureId);

    std::cout
        << "Diligent Vulkan primitive, alpha-mode, indexed and non-indexed textured mesh readback,"
           " motion-vector output"
        << (meshPath != nullptr ? " and O3D geometry/UVs" : "")
        << ", generated road, prepared map-tile submission, triangle, offscreen target, native "
           "device/queue/command-buffer/image handles, "
           "layout handoff, scene history, scaled SMAA/FXAA composition, motion and linear-depth "
           "debug visualization, UI overlay, and multi-frame presentation passed.\n";
}

} // namespace

int main(int argc, char** argv) {
    const std::string_view argument = argc == 2 ? std::string_view(argv[1]) : std::string_view{};
    const bool installedMapTerrain = argc == 4 && std::string_view(argv[1]) == "--map-terrain";
    const bool mapTileCacheOnly = argument == "--tile-cache-only";
    const bool vehicleRenderingOnly = argument == "--vehicle-rendering-only";
    const bool hasMeshFixture = argc == 2 && !mapTileCacheOnly && !vehicleRenderingOnly;
    const bool unrecognizedOption = argc == 2 && argument.starts_with("--") &&
                                    !mapTileCacheOnly && !vehicleRenderingOnly;
    if ((argc > 2 && !installedMapTerrain) || unrecognizedOption) {
        std::cerr << "Usage: OpenBusDiligentVulkanProbe "
                     "[O3D fixture path | --tile-cache-only | --vehicle-rendering-only | "
                     "--map-terrain <map-directory> <omsi-root>]\n";
        return 1;
    }
    const std::filesystem::path meshPath = hasMeshFixture ? std::filesystem::path(argv[1])
                                                          : std::filesystem::path{};
#if defined(__linux__)
    glfwInitHint(GLFW_PLATFORM, GLFW_PLATFORM_X11);
#endif
    if (glfwInit() != GLFW_TRUE || glfwVulkanSupported() != GLFW_TRUE) {
        std::cerr << "GLFW could not initialize Vulkan for the Diligent probe.\n";
        glfwTerminate();
        return 77;
    }

    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    GLFWwindow* window = glfwCreateWindow(320, 240, "Diligent Vulkan Probe", nullptr, nullptr);
    if (window == nullptr) {
        std::cerr << "GLFW could not create a Vulkan-compatible window.\n";
        glfwTerminate();
        return 77;
    }

    int result = 0;
    try {
        runProbe(window, hasMeshFixture ? &meshPath : nullptr, mapTileCacheOnly,
                 vehicleRenderingOnly,
                 installedMapTerrain ? std::filesystem::path(argv[2]) : std::filesystem::path{},
                 installedMapTerrain ? std::filesystem::path(argv[3]) : std::filesystem::path{});
        if (diligentErrors.load() != 0) {
            std::cerr << "Diligent Vulkan probe reported engine errors.\n";
            result = 1;
        }
    } catch (const std::exception& error) {
        std::cerr << "Diligent Vulkan probe failed: " << error.what() << '\n';
        result = 1;
    }

    glfwDestroyWindow(window);
    glfwTerminate();
    return result;
}
