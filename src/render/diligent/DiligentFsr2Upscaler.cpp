#include "render/diligent/DiligentTemporalUpscaler.h"

#include "core/Logger.h"
#include "render/diligent/DiligentFsr2Shaders.h"

#include <ffx_fsr2.h>

#include <Common/interface/RefCntAutoPtr.hpp>
#include <Graphics/GraphicsAccessories/interface/GraphicsAccessories.hpp>
#include <Graphics/GraphicsEngine/interface/Buffer.h>
#include <Graphics/GraphicsEngine/interface/DeviceContext.h>
#include <Graphics/GraphicsEngine/interface/PipelineState.h>
#include <Graphics/GraphicsEngine/interface/RenderDevice.h>
#include <Graphics/GraphicsEngine/interface/Shader.h>
#include <Graphics/GraphicsEngine/interface/ShaderResourceBinding.h>
#include <Graphics/GraphicsEngine/interface/Texture.h>
#include <Graphics/GraphicsEngine/interface/TextureView.h>
#include <Graphics/GraphicsTools/interface/ShaderSourceFactoryUtils.h>

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <cwchar>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace openbus::rendering {
namespace {

Logger fsr2Log("FSR2");

std::string narrow(const wchar_t* text) {
    std::string result;
    if (text == nullptr) {
        return result;
    }
    for (; *text != L'\0'; ++text) {
        result.push_back(*text < 0x80 ? static_cast<char>(*text) : '?');
    }
    return result;
}

void copyWide(wchar_t (&destination)[64], const std::string& source) {
    const std::size_t count = std::min<std::size_t>(source.size(), 63);
    for (std::size_t index = 0; index < count; ++index) {
        destination[index] = static_cast<wchar_t>(static_cast<unsigned char>(source[index]));
    }
    destination[count] = L'\0';
}

Diligent::TEXTURE_FORMAT toDiligentFormat(FfxSurfaceFormat format) {
    using namespace Diligent;
    switch (format) {
    case FFX_SURFACE_FORMAT_R32G32B32A32_TYPELESS:
        return TEX_FORMAT_RGBA32_TYPELESS;
    case FFX_SURFACE_FORMAT_R32G32B32A32_FLOAT:
        return TEX_FORMAT_RGBA32_FLOAT;
    case FFX_SURFACE_FORMAT_R16G16B16A16_FLOAT:
        return TEX_FORMAT_RGBA16_FLOAT;
    case FFX_SURFACE_FORMAT_R16G16B16A16_UNORM:
        return TEX_FORMAT_RGBA16_UNORM;
    case FFX_SURFACE_FORMAT_R32G32_FLOAT:
        return TEX_FORMAT_RG32_FLOAT;
    case FFX_SURFACE_FORMAT_R32_UINT:
        return TEX_FORMAT_R32_UINT;
    case FFX_SURFACE_FORMAT_R8G8B8A8_TYPELESS:
        return TEX_FORMAT_RGBA8_TYPELESS;
    case FFX_SURFACE_FORMAT_R8G8B8A8_UNORM:
        return TEX_FORMAT_RGBA8_UNORM;
    case FFX_SURFACE_FORMAT_R11G11B10_FLOAT:
        return TEX_FORMAT_R11G11B10_FLOAT;
    case FFX_SURFACE_FORMAT_R16G16_FLOAT:
        return TEX_FORMAT_RG16_FLOAT;
    case FFX_SURFACE_FORMAT_R16G16_UINT:
        return TEX_FORMAT_RG16_UINT;
    case FFX_SURFACE_FORMAT_R16_FLOAT:
        return TEX_FORMAT_R16_FLOAT;
    case FFX_SURFACE_FORMAT_R16_UINT:
        return TEX_FORMAT_R16_UINT;
    case FFX_SURFACE_FORMAT_R16_UNORM:
        return TEX_FORMAT_R16_UNORM;
    case FFX_SURFACE_FORMAT_R16_SNORM:
        return TEX_FORMAT_R16_SNORM;
    case FFX_SURFACE_FORMAT_R8_UNORM:
        return TEX_FORMAT_R8_UNORM;
    case FFX_SURFACE_FORMAT_R8_UINT:
        return TEX_FORMAT_R8_UINT;
    case FFX_SURFACE_FORMAT_R8G8_UNORM:
        return TEX_FORMAT_RG8_UNORM;
    case FFX_SURFACE_FORMAT_R32_FLOAT:
        return TEX_FORMAT_R32_FLOAT;
    case FFX_SURFACE_FORMAT_UNKNOWN:
        break;
    }
    return TEX_FORMAT_UNKNOWN;
}

FfxSurfaceFormat toFfxFormat(Diligent::TEXTURE_FORMAT format) {
    using namespace Diligent;
    switch (format) {
    case TEX_FORMAT_RGBA32_FLOAT:
        return FFX_SURFACE_FORMAT_R32G32B32A32_FLOAT;
    case TEX_FORMAT_RGBA16_FLOAT:
        return FFX_SURFACE_FORMAT_R16G16B16A16_FLOAT;
    case TEX_FORMAT_RGBA16_UNORM:
        return FFX_SURFACE_FORMAT_R16G16B16A16_UNORM;
    case TEX_FORMAT_RG32_FLOAT:
        return FFX_SURFACE_FORMAT_R32G32_FLOAT;
    case TEX_FORMAT_R32_UINT:
        return FFX_SURFACE_FORMAT_R32_UINT;
    case TEX_FORMAT_RGBA8_UNORM:
    case TEX_FORMAT_RGBA8_UNORM_SRGB:
    case TEX_FORMAT_BGRA8_UNORM:
    case TEX_FORMAT_BGRA8_UNORM_SRGB:
        return FFX_SURFACE_FORMAT_R8G8B8A8_UNORM;
    case TEX_FORMAT_R11G11B10_FLOAT:
        return FFX_SURFACE_FORMAT_R11G11B10_FLOAT;
    case TEX_FORMAT_RG16_FLOAT:
        return FFX_SURFACE_FORMAT_R16G16_FLOAT;
    case TEX_FORMAT_R16_FLOAT:
        return FFX_SURFACE_FORMAT_R16_FLOAT;
    case TEX_FORMAT_R16_UNORM:
        return FFX_SURFACE_FORMAT_R16_UNORM;
    case TEX_FORMAT_R8_UNORM:
        return FFX_SURFACE_FORMAT_R8_UNORM;
    case TEX_FORMAT_RG8_UNORM:
        return FFX_SURFACE_FORMAT_R8G8_UNORM;
    case TEX_FORMAT_R32_FLOAT:
    case TEX_FORMAT_D32_FLOAT:
        return FFX_SURFACE_FORMAT_R32_FLOAT;
    default:
        return FFX_SURFACE_FORMAT_UNKNOWN;
    }
}

const char* passSourceFile(FfxFsr2Pass pass) {
    switch (pass) {
    case FFX_FSR2_PASS_DEPTH_CLIP:
        return "ffx_fsr2_depth_clip_pass.glsl";
    case FFX_FSR2_PASS_RECONSTRUCT_PREVIOUS_DEPTH:
        return "ffx_fsr2_reconstruct_previous_depth_pass.glsl";
    case FFX_FSR2_PASS_LOCK:
        return "ffx_fsr2_lock_pass.glsl";
    case FFX_FSR2_PASS_ACCUMULATE:
    case FFX_FSR2_PASS_ACCUMULATE_SHARPEN:
        return "ffx_fsr2_accumulate_pass.glsl";
    case FFX_FSR2_PASS_RCAS:
        return "ffx_fsr2_rcas_pass.glsl";
    case FFX_FSR2_PASS_COMPUTE_LUMINANCE_PYRAMID:
        return "ffx_fsr2_compute_luminance_pyramid_pass.glsl";
    case FFX_FSR2_PASS_GENERATE_REACTIVE:
        return "ffx_fsr2_autogen_reactive_pass.glsl";
    case FFX_FSR2_PASS_TCR_AUTOGENERATE:
        return "ffx_fsr2_tcr_autogen_pass.glsl";
    case FFX_FSR2_PASS_COUNT:
        break;
    }
    return nullptr;
}

struct Fsr2Texture {
    Diligent::RefCntAutoPtr<Diligent::ITexture> owned;
    Diligent::ITextureView* srv = nullptr;
    // UAV and render-target views per mip level; external outputs only provide mip 0.
    std::vector<Diligent::ITextureView*> uavs;
    std::vector<Diligent::RefCntAutoPtr<Diligent::ITextureView>> ownedViews;
    std::vector<Diligent::ITextureView*> rtvs;
    FfxResourceDescription description{};
};

struct Fsr2Pipeline {
    Diligent::RefCntAutoPtr<Diligent::IPipelineState> state;
    Diligent::RefCntAutoPtr<Diligent::IShaderResourceBinding> binding;
    std::vector<Diligent::IShaderResourceVariable*> srvs;
    std::vector<Diligent::IShaderResourceVariable*> uavs;
    std::vector<Diligent::IShaderResourceVariable*> constantBuffers;
    std::vector<Diligent::IBuffer*> constantBufferObjects;
};

// Implements the FfxFsr2Interface callbacks on top of Diligent. The FSR2 core reaches this object
// through FfxFsr2Interface::scratchBuffer.
class Fsr2Backend {
  public:
    explicit Fsr2Backend(Diligent::IRenderDevice& device) : device_(device) {
        const auto files = fsr2EmbeddedShaderFiles();
        std::vector<Diligent::MemoryShaderSourceFileInfo> sources;
        sources.reserve(files.size());
        for (const auto& file : files) {
            sources.emplace_back(file.name, reinterpret_cast<const char*>(file.data),
                                 static_cast<Diligent::Uint32>(file.size));
        }
        Diligent::CreateMemoryShaderSourceFactory(
            {sources.data(), static_cast<Diligent::Uint32>(sources.size()), true}, &sourceFactory_);
        const auto& features = device.GetDeviceInfo().Features;
        const auto& waveOps = device.GetAdapterInfo().WaveOp;
        waveOperations_ = features.WaveOp == Diligent::DEVICE_FEATURE_STATE_ENABLED &&
                          (waveOps.SupportedStages & Diligent::SHADER_TYPE_COMPUTE) != 0 &&
                          (waveOps.Features & Diligent::WAVE_FEATURE_QUAD) != 0;
    }

    FfxFsr2Interface makeInterface() {
        FfxFsr2Interface callbacks{};
        callbacks.fpCreateBackendContext = [](FfxFsr2Interface*, FfxDevice) { return FFX_OK; };
        callbacks.fpGetDeviceCapabilities = &Fsr2Backend::getDeviceCapabilities;
        callbacks.fpDestroyBackendContext = [](FfxFsr2Interface*) { return FFX_OK; };
        callbacks.fpCreateResource = &Fsr2Backend::createResource;
        callbacks.fpRegisterResource = &Fsr2Backend::registerResource;
        callbacks.fpUnregisterResources = &Fsr2Backend::unregisterResources;
        callbacks.fpGetResourceDescription = &Fsr2Backend::getResourceDescription;
        callbacks.fpDestroyResource = &Fsr2Backend::destroyResource;
        callbacks.fpCreatePipeline = &Fsr2Backend::createPipeline;
        callbacks.fpDestroyPipeline = &Fsr2Backend::destroyPipeline;
        callbacks.fpScheduleGpuJob = &Fsr2Backend::scheduleGpuJob;
        callbacks.fpExecuteGpuJobs = &Fsr2Backend::executeGpuJobs;
        callbacks.scratchBuffer = this;
        callbacks.scratchBufferSize = sizeof(*this);
        return callbacks;
    }

    [[nodiscard]] bool hasSourceFactory() const noexcept {
        return sourceFactory_ != nullptr;
    }
    [[nodiscard]] const std::string& lastError() const noexcept {
        return lastError_;
    }
    void clearError() {
        lastError_.clear();
    }

    FfxResource externalResource(Diligent::ITextureView* view, const wchar_t* name) {
        FfxResource resource{};
        resource.resource = view;
        std::wcsncpy(resource.name, name, 63);
        if (view != nullptr) {
            const auto& desc = view->GetTexture()->GetDesc();
            resource.description.type = FFX_RESOURCE_TYPE_TEXTURE2D;
            resource.description.format = toFfxFormat(desc.Format);
            resource.description.width = desc.Width;
            resource.description.height = desc.Height;
            resource.description.depth = 1;
            resource.description.mipCount = 1;
            resource.isDepth = desc.Format == Diligent::TEX_FORMAT_D32_FLOAT;
        }
        resource.state =
            view != nullptr && view->GetDesc().ViewType == Diligent::TEXTURE_VIEW_UNORDERED_ACCESS
                ? FFX_RESOURCE_STATE_UNORDERED_ACCESS
                : FFX_RESOURCE_STATE_COMPUTE_READ;
        return resource;
    }

  private:
    static Fsr2Backend& self(FfxFsr2Interface* callbacks) {
        return *static_cast<Fsr2Backend*>(callbacks->scratchBuffer);
    }

    FfxErrorCode fail(std::string message) {
        lastError_ = std::move(message);
        fsr2Log.Error(lastError_);
        return FFX_ERROR_BACKEND_API_ERROR;
    }

    static FfxErrorCode getDeviceCapabilities(FfxFsr2Interface* callbacks,
                                              FfxDeviceCapabilities* capabilities, FfxDevice) {
        auto& backend = self(callbacks);
        const auto& waveOps = backend.device_.GetAdapterInfo().WaveOp;
        *capabilities = {};
        capabilities->minimumSupportedShaderModel =
            backend.waveOperations_ ? FFX_SHADER_MODEL_6_0 : FFX_SHADER_MODEL_5_1;
        capabilities->waveLaneCountMin = std::max<Diligent::Uint32>(waveOps.MinSize, 32);
        capabilities->waveLaneCountMax = std::max<Diligent::Uint32>(waveOps.MaxSize, 32);
        // The embedded passes are compiled without the FP16 permutation.
        capabilities->fp16Supported = false;
        capabilities->raytracingSupported = false;
        return FFX_OK;
    }

    static FfxErrorCode createResource(FfxFsr2Interface* callbacks,
                                       const FfxCreateResourceDescription* create,
                                       FfxResourceInternal* out) {
        using namespace Diligent;
        auto& backend = self(callbacks);
        const auto& ffxDesc = create->resourceDescription;
        TextureDesc desc;
        const std::string name = narrow(create->name);
        desc.Name = name.c_str();
        desc.Type = RESOURCE_DIM_TEX_2D;
        desc.Width = std::max<Uint32>(ffxDesc.width, 1);
        desc.Height = std::max<Uint32>(ffxDesc.height, 1);
        desc.Format = toDiligentFormat(ffxDesc.format);
        if (desc.Format == TEX_FORMAT_UNKNOWN) {
            return backend.fail("Unsupported FSR2 surface format for " + name);
        }
        desc.MipLevels = ffxDesc.mipCount == 0 ? ComputeMipLevelsCount(desc.Width, desc.Height)
                                               : ffxDesc.mipCount;
        desc.Usage = USAGE_DEFAULT;
        desc.BindFlags = BIND_SHADER_RESOURCE;
        if ((create->usage & FFX_RESOURCE_USAGE_UAV) != 0) {
            desc.BindFlags |= BIND_UNORDERED_ACCESS;
        }
        const auto& formatAttributes = GetTextureFormatAttribs(desc.Format);
        const bool integerFormat = formatAttributes.ComponentType == COMPONENT_TYPE_UINT ||
                                   formatAttributes.ComponentType == COMPONENT_TYPE_SINT;
        // FSR2 clears history surfaces with float clears, which map to render-target clears.
        if (create->usage != FFX_RESOURCE_USAGE_READ_ONLY && !integerFormat) {
            desc.BindFlags |= BIND_RENDER_TARGET;
        }

        TextureSubResData subresource;
        TextureData initialData;
        if (create->initData != nullptr && create->initDataSize > 0) {
            subresource.pData = create->initData;
            subresource.Stride = static_cast<Uint64>(desc.Width) * formatAttributes.ComponentSize *
                                 formatAttributes.NumComponents;
            initialData.pSubResources = &subresource;
            initialData.NumSubresources = 1;
            if (desc.MipLevels != 1) {
                return backend.fail("FSR2 initial data requires a single-mip surface: " + name);
            }
        }

        Fsr2Texture texture;
        backend.device_.CreateTexture(
            desc, initialData.NumSubresources > 0 ? &initialData : nullptr, &texture.owned);
        if (!texture.owned) {
            return backend.fail("Failed to create FSR2 surface " + name);
        }
        texture.srv = texture.owned->GetDefaultView(TEXTURE_VIEW_SHADER_RESOURCE);
        for (Uint32 mip = 0; mip < desc.MipLevels; ++mip) {
            if ((desc.BindFlags & BIND_UNORDERED_ACCESS) != 0) {
                TextureViewDesc viewDesc;
                viewDesc.ViewType = TEXTURE_VIEW_UNORDERED_ACCESS;
                viewDesc.TextureDim = RESOURCE_DIM_TEX_2D;
                viewDesc.MostDetailedMip = mip;
                viewDesc.NumMipLevels = 1;
                RefCntAutoPtr<ITextureView> view;
                texture.owned->CreateView(viewDesc, &view);
                if (!view) {
                    return backend.fail("Failed to create FSR2 storage view for " + name);
                }
                texture.uavs.push_back(view);
                texture.ownedViews.push_back(std::move(view));
            }
            if ((desc.BindFlags & BIND_RENDER_TARGET) != 0) {
                TextureViewDesc viewDesc;
                viewDesc.ViewType = TEXTURE_VIEW_RENDER_TARGET;
                viewDesc.TextureDim = RESOURCE_DIM_TEX_2D;
                viewDesc.MostDetailedMip = mip;
                viewDesc.NumMipLevels = 1;
                RefCntAutoPtr<ITextureView> view;
                texture.owned->CreateView(viewDesc, &view);
                if (!view) {
                    return backend.fail("Failed to create FSR2 clear view for " + name);
                }
                texture.rtvs.push_back(view);
                texture.ownedViews.push_back(std::move(view));
            }
        }
        texture.description = ffxDesc;
        texture.description.type = FFX_RESOURCE_TYPE_TEXTURE2D;
        texture.description.mipCount = desc.MipLevels;

        out->internalIndex = static_cast<int32_t>(backend.textures_.size());
        backend.textures_.push_back(std::move(texture));
        backend.internalTextureCount_ = backend.textures_.size();
        return FFX_OK;
    }

    static FfxErrorCode registerResource(FfxFsr2Interface* callbacks, const FfxResource* resource,
                                         FfxResourceInternal* out) {
        auto& backend = self(callbacks);
        auto* view = static_cast<Diligent::ITextureView*>(resource->resource);
        if (view == nullptr) {
            out->internalIndex = -1;
            return FFX_OK;
        }
        Fsr2Texture texture;
        if (view->GetDesc().ViewType == Diligent::TEXTURE_VIEW_UNORDERED_ACCESS) {
            texture.uavs.push_back(view);
        } else {
            texture.srv = view;
        }
        texture.description = resource->description;
        out->internalIndex = static_cast<int32_t>(backend.textures_.size());
        backend.textures_.push_back(std::move(texture));
        return FFX_OK;
    }

    static FfxErrorCode unregisterResources(FfxFsr2Interface* callbacks) {
        auto& backend = self(callbacks);
        backend.textures_.resize(backend.internalTextureCount_);
        return FFX_OK;
    }

    static FfxResourceDescription getResourceDescription(FfxFsr2Interface* callbacks,
                                                         FfxResourceInternal resource) {
        auto& backend = self(callbacks);
        if (resource.internalIndex < 0 ||
            static_cast<std::size_t>(resource.internalIndex) >= backend.textures_.size()) {
            return {};
        }
        return backend.textures_[static_cast<std::size_t>(resource.internalIndex)].description;
    }

    static FfxErrorCode destroyResource(FfxFsr2Interface* callbacks, FfxResourceInternal resource) {
        auto& backend = self(callbacks);
        if (resource.internalIndex >= 0 &&
            static_cast<std::size_t>(resource.internalIndex) < backend.textures_.size()) {
            backend.textures_[static_cast<std::size_t>(resource.internalIndex)] = {};
        }
        return FFX_OK;
    }

    static FfxErrorCode createPipeline(FfxFsr2Interface* callbacks, FfxFsr2Pass pass,
                                       const FfxPipelineDescription* description,
                                       FfxPipelineState* out) {
        using namespace Diligent;
        auto& backend = self(callbacks);
        const char* sourceFile = passSourceFile(pass);
        if (sourceFile == nullptr) {
            return backend.fail("Unknown FSR2 pass");
        }
        const uint32_t flags = description->contextFlags;
        auto flag = [](bool value) { return value ? "1" : "0"; };
        std::vector<ShaderMacro> macros = {
            {"FFX_GPU", "1"},
            {"FFX_GLSL", "1"},
            {"FFX_HALF", "0"},
            {"FFX_FSR2_OPTION_HDR_COLOR_INPUT",
             flag((flags & FFX_FSR2_ENABLE_HIGH_DYNAMIC_RANGE) != 0)},
            {"FFX_FSR2_OPTION_LOW_RESOLUTION_MOTION_VECTORS",
             flag((flags & FFX_FSR2_ENABLE_DISPLAY_RESOLUTION_MOTION_VECTORS) == 0)},
            {"FFX_FSR2_OPTION_JITTERED_MOTION_VECTORS",
             flag((flags & FFX_FSR2_ENABLE_MOTION_VECTORS_JITTER_CANCELLATION) != 0)},
            {"FFX_FSR2_OPTION_INVERTED_DEPTH", flag((flags & FFX_FSR2_ENABLE_DEPTH_INVERTED) != 0)},
            {"FFX_FSR2_OPTION_APPLY_SHARPENING", flag(pass == FFX_FSR2_PASS_ACCUMULATE_SHARPEN)},
            {"FFX_FSR2_OPTION_REPROJECT_USE_LANCZOS_TYPE", "0"},
        };
        if (!backend.waveOperations_) {
            macros.push_back({"SPD_NO_WAVE_OPERATIONS", "1"});
        }

        const std::string name = std::string("OpenBus FSR2 ") + sourceFile +
                                 (pass == FFX_FSR2_PASS_ACCUMULATE_SHARPEN ? " (sharpen)" : "");
        ShaderCreateInfo shaderInfo;
        shaderInfo.FilePath = sourceFile;
        shaderInfo.pShaderSourceStreamFactory = backend.sourceFactory_;
        shaderInfo.SourceLanguage = SHADER_SOURCE_LANGUAGE_GLSL_VERBATIM;
        shaderInfo.Desc.ShaderType = SHADER_TYPE_COMPUTE;
        shaderInfo.Desc.Name = name.c_str();
        shaderInfo.EntryPoint = "main";
        shaderInfo.Macros = {macros.data(), static_cast<Uint32>(macros.size())};
        RefCntAutoPtr<IDataBlob> compilerOutput;
        RefCntAutoPtr<IShader> shader;
        backend.device_.CreateShader(shaderInfo, &shader, &compilerOutput);
        if (!shader) {
            std::string message = "Failed to compile FSR2 pass " + name;
            if (compilerOutput && compilerOutput->GetSize() > 0) {
                message += ": ";
                message.append(
                    static_cast<const char*>(compilerOutput->GetConstDataPtr()),
                    std::strlen(static_cast<const char*>(compilerOutput->GetConstDataPtr())));
            }
            return backend.fail(std::move(message));
        }

        const SamplerDesc pointClamp{FILTER_TYPE_POINT,     FILTER_TYPE_POINT,
                                     FILTER_TYPE_POINT,     TEXTURE_ADDRESS_CLAMP,
                                     TEXTURE_ADDRESS_CLAMP, TEXTURE_ADDRESS_CLAMP};
        const SamplerDesc linearClamp{FILTER_TYPE_LINEAR,    FILTER_TYPE_LINEAR,
                                      FILTER_TYPE_LINEAR,    TEXTURE_ADDRESS_CLAMP,
                                      TEXTURE_ADDRESS_CLAMP, TEXTURE_ADDRESS_CLAMP};
        const ImmutableSamplerDesc samplers[] = {
            {SHADER_TYPE_COMPUTE, "s_PointClamp", pointClamp},
            {SHADER_TYPE_COMPUTE, "s_LinearClamp", linearClamp},
        };
        ComputePipelineStateCreateInfo pipelineInfo;
        pipelineInfo.PSODesc.Name = name.c_str();
        pipelineInfo.PSODesc.ResourceLayout.DefaultVariableType =
            SHADER_RESOURCE_VARIABLE_TYPE_DYNAMIC;
        pipelineInfo.PSODesc.ResourceLayout.ImmutableSamplers = samplers;
        pipelineInfo.PSODesc.ResourceLayout.NumImmutableSamplers =
            static_cast<Uint32>(std::size(samplers));
        pipelineInfo.pCS = shader;
        auto pipeline = std::make_unique<Fsr2Pipeline>();
        backend.device_.CreateComputePipelineState(pipelineInfo, &pipeline->state);
        if (!pipeline->state) {
            return backend.fail("Failed to create FSR2 pipeline " + name);
        }
        pipeline->state->CreateShaderResourceBinding(&pipeline->binding, true);
        if (!pipeline->binding) {
            return backend.fail("Failed to create FSR2 bindings for " + name);
        }

        *out = {};
        out->pipeline = pipeline.get();
        const Uint32 resourceCount = shader->GetResourceCount();
        for (Uint32 index = 0; index < resourceCount; ++index) {
            ShaderResourceDesc resource;
            shader->GetResourceDesc(index, resource);
            std::string resourceName = resource.Name;
            auto* variable =
                pipeline->binding->GetVariableByName(SHADER_TYPE_COMPUTE, resource.Name);
            switch (resource.Type) {
            case SHADER_RESOURCE_TYPE_TEXTURE_SRV:
                if (out->srvCount >= FFX_MAX_NUM_SRVS || variable == nullptr) {
                    return backend.fail("Unexpected FSR2 texture binding " + resourceName);
                }
                out->srvResourceBindings[out->srvCount].slotIndex = out->srvCount;
                copyWide(out->srvResourceBindings[out->srvCount].name, resourceName);
                pipeline->srvs.push_back(variable);
                ++out->srvCount;
                break;
            case SHADER_RESOURCE_TYPE_TEXTURE_UAV:
                if (out->uavCount >= FFX_MAX_NUM_UAVS || variable == nullptr) {
                    return backend.fail("Unexpected FSR2 storage binding " + resourceName);
                }
                out->uavResourceBindings[out->uavCount].slotIndex = out->uavCount;
                copyWide(out->uavResourceBindings[out->uavCount].name, resourceName);
                pipeline->uavs.push_back(variable);
                ++out->uavCount;
                break;
            case SHADER_RESOURCE_TYPE_CONSTANT_BUFFER: {
                if (out->constCount >= FFX_MAX_NUM_CONST_BUFFERS || variable == nullptr) {
                    return backend.fail("Unexpected FSR2 constant buffer " + resourceName);
                }
                // glslang reflects the block type name (cbFSR2_t); the core expects cbFSR2.
                std::string coreName = resourceName;
                if (coreName.size() > 2 && coreName.ends_with("_t")) {
                    coreName.resize(coreName.size() - 2);
                }
                out->cbResourceBindings[out->constCount].slotIndex = out->constCount;
                copyWide(out->cbResourceBindings[out->constCount].name, coreName);
                auto& buffer = backend.constantBuffers_[coreName];
                if (!buffer) {
                    BufferDesc bufferDesc;
                    const std::string bufferName = "OpenBus FSR2 " + coreName;
                    bufferDesc.Name = bufferName.c_str();
                    bufferDesc.Size = FFX_MAX_CONST_SIZE * sizeof(uint32_t);
                    bufferDesc.BindFlags = BIND_UNIFORM_BUFFER;
                    bufferDesc.Usage = USAGE_DYNAMIC;
                    bufferDesc.CPUAccessFlags = CPU_ACCESS_WRITE;
                    backend.device_.CreateBuffer(bufferDesc, nullptr, &buffer);
                    if (!buffer) {
                        return backend.fail("Failed to create FSR2 constant buffer " + coreName);
                    }
                }
                variable->Set(buffer);
                pipeline->constantBuffers.push_back(variable);
                pipeline->constantBufferObjects.push_back(buffer);
                ++out->constCount;
                break;
            }
            case SHADER_RESOURCE_TYPE_SAMPLER:
                break;
            default:
                return backend.fail("Unsupported FSR2 resource kind for " + resourceName);
            }
        }
        backend.pipelines_.push_back(std::move(pipeline));
        return FFX_OK;
    }

    static FfxErrorCode destroyPipeline(FfxFsr2Interface* callbacks, FfxPipelineState* state) {
        auto& backend = self(callbacks);
        if (state == nullptr || state->pipeline == nullptr) {
            return FFX_OK;
        }
        std::erase_if(backend.pipelines_, [&](const std::unique_ptr<Fsr2Pipeline>& pipeline) {
            return pipeline.get() == state->pipeline;
        });
        state->pipeline = nullptr;
        return FFX_OK;
    }

    static FfxErrorCode scheduleGpuJob(FfxFsr2Interface* callbacks,
                                       const FfxGpuJobDescription* job) {
        self(callbacks).jobs_.push_back(*job);
        return FFX_OK;
    }

    Fsr2Texture* texture(FfxResourceInternal resource) {
        if (resource.internalIndex < 0 ||
            static_cast<std::size_t>(resource.internalIndex) >= textures_.size()) {
            return nullptr;
        }
        return &textures_[static_cast<std::size_t>(resource.internalIndex)];
    }

    FfxErrorCode executeCompute(Diligent::IDeviceContext& context,
                                const FfxComputeJobDescription& job) {
        using namespace Diligent;
        auto* pipeline = static_cast<Fsr2Pipeline*>(job.pipeline.pipeline);
        if (pipeline == nullptr) {
            return fail("FSR2 scheduled a compute job without a pipeline");
        }
        for (std::size_t index = 0; index < pipeline->srvs.size(); ++index) {
            Fsr2Texture* source = texture(job.srvs[index]);
            if (source == nullptr || source->srv == nullptr) {
                return fail("FSR2 texture input is missing: " + narrow(job.srvNames[index]));
            }
            pipeline->srvs[index]->Set(source->srv);
        }
        for (std::size_t index = 0; index < pipeline->uavs.size(); ++index) {
            Fsr2Texture* target = texture(job.uavs[index]);
            const uint32_t mip = job.uavMip[index];
            if (target == nullptr || mip >= target->uavs.size()) {
                return fail("FSR2 storage output is missing: " + narrow(job.uavNames[index]));
            }
            pipeline->uavs[index]->Set(target->uavs[mip]);
        }
        for (std::size_t index = 0; index < pipeline->constantBufferObjects.size(); ++index) {
            const FfxConstantBuffer& constants = job.cbs[index];
            void* mapped = nullptr;
            context.MapBuffer(pipeline->constantBufferObjects[index], MAP_WRITE, MAP_FLAG_DISCARD,
                              mapped);
            if (mapped == nullptr) {
                return fail("Failed to map FSR2 constants");
            }
            std::memset(mapped, 0, FFX_MAX_CONST_SIZE * sizeof(uint32_t));
            std::memcpy(mapped, constants.data,
                        std::min<uint32_t>(constants.uint32Size, FFX_MAX_CONST_SIZE) *
                            sizeof(uint32_t));
            context.UnmapBuffer(pipeline->constantBufferObjects[index], MAP_WRITE);
        }
        context.SetPipelineState(pipeline->state);
        context.CommitShaderResources(pipeline->binding, RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
        context.DispatchCompute(
            DispatchComputeAttribs{job.dimensions[0], job.dimensions[1], job.dimensions[2]});
        return FFX_OK;
    }

    static FfxErrorCode executeGpuJobs(FfxFsr2Interface* callbacks, FfxCommandList commandList) {
        using namespace Diligent;
        auto& backend = self(callbacks);
        auto& context = *static_cast<IDeviceContext*>(commandList);
        FfxErrorCode result = FFX_OK;
        for (const auto& job : backend.jobs_) {
            if (result != FFX_OK) {
                break;
            }
            switch (job.jobType) {
            case FFX_GPU_JOB_CLEAR_FLOAT: {
                Fsr2Texture* target = backend.texture(job.clearJobDescriptor.target);
                if (target == nullptr || target->rtvs.empty()) {
                    result = backend.fail("FSR2 clear target is not clearable");
                    break;
                }
                for (ITextureView* view : target->rtvs) {
                    context.ClearRenderTarget(view, job.clearJobDescriptor.color,
                                              RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
                }
                break;
            }
            case FFX_GPU_JOB_COPY: {
                Fsr2Texture* source = backend.texture(job.copyJobDescriptor.src);
                Fsr2Texture* destination = backend.texture(job.copyJobDescriptor.dst);
                if (source == nullptr || destination == nullptr || !source->owned ||
                    !destination->owned) {
                    result = backend.fail("FSR2 copy job references an unknown surface");
                    break;
                }
                CopyTextureAttribs copy{source->owned, RESOURCE_STATE_TRANSITION_MODE_TRANSITION,
                                        destination->owned,
                                        RESOURCE_STATE_TRANSITION_MODE_TRANSITION};
                context.CopyTexture(copy);
                break;
            }
            case FFX_GPU_JOB_COMPUTE:
                result = backend.executeCompute(context, job.computeJobDescriptor);
                break;
            }
        }
        backend.jobs_.clear();
        return result;
    }

    Diligent::IRenderDevice& device_;
    Diligent::RefCntAutoPtr<Diligent::IShaderSourceInputStreamFactory> sourceFactory_;
    std::vector<Fsr2Texture> textures_;
    std::size_t internalTextureCount_ = 0;
    std::vector<std::unique_ptr<Fsr2Pipeline>> pipelines_;
    std::unordered_map<std::string, Diligent::RefCntAutoPtr<Diligent::IBuffer>> constantBuffers_;
    std::vector<FfxGpuJobDescription> jobs_;
    std::string lastError_;
    bool waveOperations_ = false;
};

std::string errorText(FfxErrorCode code) {
    char buffer[24];
    std::snprintf(buffer, sizeof(buffer), "0x%08X", static_cast<unsigned int>(code));
    return buffer;
}

void logFsr2Message(FfxFsr2MsgType type, const wchar_t* message) {
    const std::string text = narrow(message);
    if (type == FFX_FSR2_MESSAGE_TYPE_ERROR) {
        fsr2Log.Error(text);
    } else {
        fsr2Log.Warning(text);
    }
}

class DiligentFsr2Upscaler final : public DiligentTemporalUpscaler {
  public:
    DiligentFsr2Upscaler(Diligent::IRenderDevice& device,
                         const DiligentTemporalUpscalerCreateInfo& createInfo)
        : device_(&device), backend_(std::make_unique<Fsr2Backend>(device)),
          context_(std::make_unique<FfxFsr2Context>()), createInfo_(createInfo) {}

    ~DiligentFsr2Upscaler() override {
        if (created_) {
            ffxFsr2ContextDestroy(context_.get());
        }
    }

    bool initialize(std::string& reason) {
        if (!backend_->hasSourceFactory()) {
            reason = "FSR 2 shaders could not be loaded";
            return false;
        }
        FfxFsr2ContextDescription description{};
        description.flags = FFX_FSR2_ENABLE_DEPTH_INVERTED |
                            FFX_FSR2_ENABLE_MOTION_VECTORS_JITTER_CANCELLATION |
                            FFX_FSR2_ENABLE_AUTO_EXPOSURE;
        description.maxRenderSize = {createInfo_.maxRenderWidth, createInfo_.maxRenderHeight};
        description.displaySize = {createInfo_.displayWidth, createInfo_.displayHeight};
        description.callbacks = backend_->makeInterface();
        // The core only checks this handle; resource creation goes through the backend.
        description.device = static_cast<FfxDevice>(device_);
        description.fpMessage = &logFsr2Message;
        const FfxErrorCode result = ffxFsr2ContextCreate(context_.get(), &description);
        if (result != FFX_OK) {
            reason = backend_->lastError().empty()
                         ? "FSR 2 context creation failed (" + errorText(result) + ")"
                         : backend_->lastError();
            return false;
        }
        created_ = true;
        return true;
    }

    [[nodiscard]] TemporalUpscalerProvider provider() const noexcept override {
        return TemporalUpscalerProvider::Fsr;
    }

    bool dispatch(Diligent::IDeviceContext& context, const DiligentTemporalUpscalerInputs& inputs,
                  std::string& error) override {
        if (inputs.color == nullptr || inputs.depth == nullptr || inputs.motionVectors == nullptr ||
            inputs.output == nullptr) {
            error = "FSR 2 inputs are incomplete";
            return false;
        }
        backend_->clearError();
        FfxFsr2DispatchDescription dispatch{};
        dispatch.commandList = &context;
        dispatch.color = backend_->externalResource(inputs.color, L"OpenBus_Color");
        dispatch.depth = backend_->externalResource(inputs.depth, L"OpenBus_Depth");
        dispatch.motionVectors =
            backend_->externalResource(inputs.motionVectors, L"OpenBus_MotionVectors");
        dispatch.exposure = backend_->externalResource(nullptr, L"OpenBus_Exposure");
        dispatch.reactive = backend_->externalResource(nullptr, L"OpenBus_Reactive");
        dispatch.transparencyAndComposition =
            backend_->externalResource(nullptr, L"OpenBus_TransparencyComposition");
        dispatch.output = backend_->externalResource(inputs.output, L"OpenBus_Upscaled");
        dispatch.jitterOffset = {inputs.jitter[0], inputs.jitter[1]};
        dispatch.motionVectorScale = {1.0F, -1.0F};
        dispatch.renderSize = {inputs.renderWidth, inputs.renderHeight};
        dispatch.enableSharpening = inputs.sharpness > 0.0F;
        dispatch.sharpness = std::clamp(inputs.sharpness, 0.0F, 1.0F);
        dispatch.frameTimeDelta = std::clamp(inputs.deltaSeconds * 1000.0F, 1.0F, 1000.0F);
        dispatch.preExposure = 1.0F;
        dispatch.reset = inputs.reset;
        dispatch.cameraNear = inputs.nearPlane;
        dispatch.cameraFar = inputs.farPlane;
        dispatch.cameraFovAngleVertical = inputs.verticalFovRadians;
        dispatch.viewSpaceToMetersFactor = 1.0F;
        const FfxErrorCode result = ffxFsr2ContextDispatch(context_.get(), &dispatch);
        if (result != FFX_OK) {
            error = backend_->lastError().empty()
                        ? "FSR 2 dispatch failed (" + errorText(result) + ")"
                        : backend_->lastError();
            return false;
        }
        return true;
    }

  private:
    Diligent::IRenderDevice* device_ = nullptr;
    // The backend must outlive the FSR2 context, which calls back into it on destruction.
    std::unique_ptr<Fsr2Backend> backend_;
    std::unique_ptr<FfxFsr2Context> context_;
    DiligentTemporalUpscalerCreateInfo createInfo_;
    bool created_ = false;
};

} // namespace

std::unique_ptr<DiligentTemporalUpscaler>
createDiligentFsr2Upscaler(Diligent::IRenderDevice& device, Diligent::IDeviceContext&,
                           const DiligentTemporalUpscalerCreateInfo& createInfo,
                           std::string& reason) {
    if (device.GetDeviceInfo().Type != Diligent::RENDER_DEVICE_TYPE_VULKAN) {
        reason = "FSR 2 requires the Vulkan renderer";
        return nullptr;
    }
    if (createInfo.maxRenderWidth == 0 || createInfo.maxRenderHeight == 0 ||
        createInfo.displayWidth == 0 || createInfo.displayHeight == 0) {
        reason = "FSR 2 needs a non-empty render and display size";
        return nullptr;
    }
    auto upscaler = std::make_unique<DiligentFsr2Upscaler>(device, createInfo);
    if (!upscaler->initialize(reason)) {
        return nullptr;
    }
    return upscaler;
}

} // namespace openbus::rendering
