#include "render/diligent/DiligentHiZOcclusionGpu.h"

#include "render/diligent/DiligentRenderUtils.h"

#include <Common/interface/RefCntAutoPtr.hpp>
#include <Graphics/GraphicsEngine/interface/Buffer.h>
#include <Graphics/GraphicsEngine/interface/BufferView.h>
#include <Graphics/GraphicsEngine/interface/DeviceContext.h>
#include <Graphics/GraphicsEngine/interface/PipelineState.h>
#include <Graphics/GraphicsEngine/interface/ShaderResourceBinding.h>
#include <Graphics/GraphicsEngine/interface/ShaderResourceVariable.h>
#include <Graphics/GraphicsEngine/interface/TextureView.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>

namespace openbus::rendering {
namespace {

constexpr char hiZComputeSource[] = R"(
struct Candidate
{
    uint Left;
    uint Top;
    uint Right;
    uint Bottom;
    float NearestReversedDepth;
    uint FirstDraw;
    uint DrawCount;
    uint CanCull;
};

struct DrawData
{
    uint ElementCount;
};

cbuffer HiZParameters
{
    uint Width;
    uint Height;
    uint SourceWidth;
    uint SourceHeight;
    uint SourceOffset;
    uint DestinationOffset;
    uint LevelCount;
    uint CandidateCount;
    uint DrawCount;
    float DepthEpsilon;
    uint2 Padding;
};

Texture2D<float> DepthTexture;
StructuredBuffer<Candidate> Candidates;
StructuredBuffer<DrawData> Draws;
RWByteAddressBuffer Pyramid;
RWByteAddressBuffer IndirectArguments;

[numthreads(8, 8, 1)]
void copyDepth(uint3 dispatchId : SV_DispatchThreadID)
{
    if (dispatchId.x >= Width || dispatchId.y >= Height)
        return;
    float depth = DepthTexture.Load(int3(dispatchId.xy, 0));
    Pyramid.Store((dispatchId.y * Width + dispatchId.x) * 4, asuint(depth));
}

[numthreads(8, 8, 1)]
void reduceDepth(uint3 dispatchId : SV_DispatchThreadID)
{
    if (dispatchId.x >= Width || dispatchId.y >= Height)
        return;
    float farthestDepth = 1.0;
    for (uint y = 0; y < 2; ++y)
    {
        for (uint x = 0; x < 2; ++x)
        {
            uint sourceX = dispatchId.x * 2 + x;
            uint sourceY = dispatchId.y * 2 + y;
            if (sourceX < SourceWidth && sourceY < SourceHeight)
            {
                uint address = (SourceOffset + sourceY * SourceWidth + sourceX) * 4;
                farthestDepth = min(farthestDepth, asfloat(Pyramid.Load(address)));
            }
        }
    }
    uint destinationAddress =
        (DestinationOffset + dispatchId.y * Width + dispatchId.x) * 4;
    Pyramid.Store(destinationAddress, asuint(farthestDepth));
}

[numthreads(64, 1, 1)]
void cullAndBuildDraws(uint3 dispatchId : SV_DispatchThreadID)
{
    if (dispatchId.x >= CandidateCount)
        return;

    Candidate candidate = Candidates[dispatchId.x];
    bool occluded = candidate.CanCull != 0;
    if (occluded)
    {
        uint mip = 0;
        uint scale = 1;
        uint mipWidth = Width;
        uint mipHeight = Height;
        uint left = candidate.Left;
        uint top = candidate.Top;
        uint right = candidate.Right - 1;
        uint bottom = candidate.Bottom - 1;
        while (mip + 1 < LevelCount &&
               (right / scale - left / scale + 1 > 4 ||
                bottom / scale - top / scale + 1 > 4))
        {
            mipWidth = (mipWidth + 1) / 2;
            mipHeight = (mipHeight + 1) / 2;
            scale *= 2;
            ++mip;
        }

        uint mipOffset = 0;
        uint levelWidth = Width;
        uint levelHeight = Height;
        for (uint level = 0; level < mip; ++level)
        {
            mipOffset += levelWidth * levelHeight;
            levelWidth = (levelWidth + 1) / 2;
            levelHeight = (levelHeight + 1) / 2;
        }

        occluded = true;
        for (uint y = top / scale; y <= bottom / scale && occluded; ++y)
        {
            for (uint x = left / scale; x <= right / scale; ++x)
            {
                uint index = mipOffset + y * mipWidth + x;
                float farthestOccluderDepth = asfloat(Pyramid.Load(index * 4));
                if (farthestOccluderDepth <=
                    candidate.NearestReversedDepth + DepthEpsilon)
                {
                    occluded = false;
                    break;
                }
            }
        }
    }

    for (uint drawIndex = 0; drawIndex < candidate.DrawCount; ++drawIndex)
    {
        uint outputIndex = candidate.FirstDraw + drawIndex;
        uint outputOffset = outputIndex * 20;
        IndirectArguments.Store(outputOffset, occluded ? 0 : Draws[outputIndex].ElementCount);
        IndirectArguments.Store(outputOffset + 4, 1);
        IndirectArguments.Store(outputOffset + 8, 0);
        IndirectArguments.Store(outputOffset + 12, 0);
        IndirectArguments.Store(outputOffset + 16, 0);
    }
}
)";

struct alignas(16) HiZParameters {
    Diligent::Uint32 width = 0;
    Diligent::Uint32 height = 0;
    Diligent::Uint32 sourceWidth = 0;
    Diligent::Uint32 sourceHeight = 0;
    Diligent::Uint32 sourceOffset = 0;
    Diligent::Uint32 destinationOffset = 0;
    Diligent::Uint32 levelCount = 0;
    Diligent::Uint32 candidateCount = 0;
    Diligent::Uint32 drawCount = 0;
    float depthEpsilon = 1.0e-4F;
    Diligent::Uint32 padding[2] = {};
};

static_assert(sizeof(HiZParameters) == 48);

struct CandidateData {
    Diligent::Uint32 left = 0;
    Diligent::Uint32 top = 0;
    Diligent::Uint32 right = 0;
    Diligent::Uint32 bottom = 0;
    float nearestReversedDepth = 0.0F;
    Diligent::Uint32 firstDraw = 0;
    Diligent::Uint32 drawCount = 0;
    Diligent::Uint32 canCull = 0;
};

struct DrawData {
    Diligent::Uint32 elementCount = 0;
};

static_assert(sizeof(CandidateData) == 32);
static_assert(sizeof(DrawData) == 4);

struct ComputePass {
    Diligent::RefCntAutoPtr<Diligent::IPipelineState> state;
    Diligent::RefCntAutoPtr<Diligent::IShaderResourceBinding> binding;
};

void updateDynamicBuffer(Diligent::IDeviceContext& context, Diligent::IBuffer& buffer,
                         const void* data, Diligent::Uint32 byteCount) {
    void* mapped = nullptr;
    context.MapBuffer(&buffer, Diligent::MAP_WRITE, Diligent::MAP_FLAG_DISCARD, mapped);
    if (mapped == nullptr) {
        throw std::runtime_error("Failed to map Hi-Z input buffer");
    }
    std::memcpy(mapped, data, byteCount);
    context.UnmapBuffer(&buffer, Diligent::MAP_WRITE);
}

void updateParameters(Diligent::IDeviceContext& context, Diligent::IBuffer& buffer,
                      const HiZParameters& parameters) {
    updateDynamicBuffer(context, buffer, &parameters, sizeof(parameters));
}

void dispatch(Diligent::IDeviceContext& context, ComputePass& pass, const HiZParameters& parameters,
              Diligent::IBuffer& parameterBuffer, Diligent::Uint32 groupCountX,
              Diligent::Uint32 groupCountY = 1) {
    updateParameters(context, parameterBuffer, parameters);
    context.SetPipelineState(pass.state);
    context.CommitShaderResources(pass.binding,
                                  Diligent::RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
    Diligent::DispatchComputeAttribs attributes;
    attributes.ThreadGroupCountX = groupCountX;
    attributes.ThreadGroupCountY = groupCountY;
    attributes.ThreadGroupCountZ = 1;
    context.DispatchCompute(attributes);
}

} // namespace

struct DiligentHiZOcclusionGpu::Impl {
    Diligent::RefCntAutoPtr<Diligent::IRenderDevice> device;
    Diligent::RefCntAutoPtr<Diligent::IShader> copyDepthShader;
    Diligent::RefCntAutoPtr<Diligent::IShader> reduceDepthShader;
    Diligent::RefCntAutoPtr<Diligent::IShader> cullShader;
    ComputePass copyDepthPass;
    ComputePass reduceDepthPass;
    ComputePass cullPass;
    Diligent::RefCntAutoPtr<Diligent::IBuffer> parameters;
    Diligent::RefCntAutoPtr<Diligent::IBuffer> pyramid;
    Diligent::RefCntAutoPtr<Diligent::IBuffer> candidates;
    Diligent::RefCntAutoPtr<Diligent::IBuffer> draws;
    Diligent::RefCntAutoPtr<Diligent::IBuffer> indirectArguments;
    Diligent::RefCntAutoPtr<Diligent::IBufferView> pyramidUav;
    Diligent::RefCntAutoPtr<Diligent::IBufferView> candidatesSrv;
    Diligent::RefCntAutoPtr<Diligent::IBufferView> drawsSrv;
    Diligent::RefCntAutoPtr<Diligent::IBufferView> indirectArgumentsUav;
    Diligent::Uint32 width = 0;
    Diligent::Uint32 height = 0;
    Diligent::Uint64 pyramidBytes = 0;
    Diligent::Uint64 candidateBytes = 0;
    Diligent::Uint64 drawBytes = 0;
    Diligent::Uint64 argumentBytes = 0;

    explicit Impl(Diligent::IRenderDevice& renderDevice) : device{&renderDevice} {
        using namespace Diligent;
        copyDepthShader = diligent_detail::createShader(renderDevice, SHADER_TYPE_COMPUTE,
                                                        "OpenBus Hi-Z depth copy", hiZComputeSource,
                                                        false, "copyDepth");
        reduceDepthShader = diligent_detail::createShader(renderDevice, SHADER_TYPE_COMPUTE,
                                                          "OpenBus Hi-Z reduction",
                                                          hiZComputeSource, false, "reduceDepth");
        cullShader = diligent_detail::createShader(renderDevice, SHADER_TYPE_COMPUTE,
                                                   "OpenBus Hi-Z scenery culling", hiZComputeSource,
                                                   false, "cullAndBuildDraws");

        const ShaderResourceVariableDesc copyVariables[] = {
            {SHADER_TYPE_COMPUTE, "HiZParameters", SHADER_RESOURCE_VARIABLE_TYPE_DYNAMIC},
            {SHADER_TYPE_COMPUTE, "DepthTexture", SHADER_RESOURCE_VARIABLE_TYPE_DYNAMIC},
            {SHADER_TYPE_COMPUTE, "Pyramid", SHADER_RESOURCE_VARIABLE_TYPE_DYNAMIC}};
        const ShaderResourceVariableDesc reduceVariables[] = {
            {SHADER_TYPE_COMPUTE, "HiZParameters", SHADER_RESOURCE_VARIABLE_TYPE_DYNAMIC},
            {SHADER_TYPE_COMPUTE, "Pyramid", SHADER_RESOURCE_VARIABLE_TYPE_DYNAMIC}};
        const ShaderResourceVariableDesc cullVariables[] = {
            {SHADER_TYPE_COMPUTE, "HiZParameters", SHADER_RESOURCE_VARIABLE_TYPE_DYNAMIC},
            {SHADER_TYPE_COMPUTE, "Candidates", SHADER_RESOURCE_VARIABLE_TYPE_DYNAMIC},
            {SHADER_TYPE_COMPUTE, "Draws", SHADER_RESOURCE_VARIABLE_TYPE_DYNAMIC},
            {SHADER_TYPE_COMPUTE, "Pyramid", SHADER_RESOURCE_VARIABLE_TYPE_DYNAMIC},
            {SHADER_TYPE_COMPUTE, "IndirectArguments", SHADER_RESOURCE_VARIABLE_TYPE_DYNAMIC}};
        const auto createPass = [&](const char* name, IShader* shader,
                                    const ShaderResourceVariableDesc* variables,
                                    Uint32 variableCount, ComputePass& output) {
            ComputePipelineStateCreateInfo pipeline;
            pipeline.PSODesc.Name = name;
            pipeline.PSODesc.ResourceLayout.Variables = variables;
            pipeline.PSODesc.ResourceLayout.NumVariables = variableCount;
            pipeline.pCS = shader;
            renderDevice.CreateComputePipelineState(pipeline, &output.state);
            if (!output.state) {
                throw std::runtime_error(std::string("Failed to create Hi-Z compute pipeline: ") +
                                         name);
            }
            output.state->CreateShaderResourceBinding(&output.binding, true);
            if (!output.binding) {
                throw std::runtime_error(std::string("Failed to create Hi-Z shader binding: ") +
                                         name);
            }
        };
        createPass("OpenBus Hi-Z depth copy PSO", copyDepthShader, copyVariables,
                   static_cast<Uint32>(std::size(copyVariables)), copyDepthPass);
        createPass("OpenBus Hi-Z reduction PSO", reduceDepthShader, reduceVariables,
                   static_cast<Uint32>(std::size(reduceVariables)), reduceDepthPass);
        createPass("OpenBus Hi-Z culling PSO", cullShader, cullVariables,
                   static_cast<Uint32>(std::size(cullVariables)), cullPass);

        BufferDesc parameterDesc;
        parameterDesc.Name = "OpenBus Hi-Z parameters";
        parameterDesc.Size = sizeof(HiZParameters);
        parameterDesc.BindFlags = BIND_UNIFORM_BUFFER;
        parameterDesc.Usage = USAGE_DYNAMIC;
        parameterDesc.CPUAccessFlags = CPU_ACCESS_WRITE;
        renderDevice.CreateBuffer(parameterDesc, nullptr, &parameters);
        if (!parameters) {
            throw std::runtime_error("Failed to create Hi-Z parameter buffer");
        }
        for (ComputePass* pass : {&copyDepthPass, &reduceDepthPass, &cullPass}) {
            auto* variable = pass->binding->GetVariableByName(SHADER_TYPE_COMPUTE, "HiZParameters");
            if (variable == nullptr) {
                throw std::runtime_error("Hi-Z parameter binding is missing");
            }
            variable->Set(parameters);
        }
    }

    static void setBufferVariable(ComputePass& pass, Diligent::SHADER_TYPE stage, const char* name,
                                  Diligent::IDeviceObject* object) {
        auto* variable = pass.binding->GetVariableByName(stage, name);
        if (variable == nullptr) {
            throw std::runtime_error(std::string("Hi-Z shader binding is missing: ") + name);
        }
        variable->Set(object);
    }

    void ensureBuffers(Diligent::Uint32 targetWidth, Diligent::Uint32 targetHeight,
                       std::size_t candidateCount, std::size_t drawCount) {
        using namespace Diligent;
        if (targetWidth == 0 || targetHeight == 0 ||
            static_cast<Uint64>(targetWidth) * targetHeight >
                std::numeric_limits<Uint32>::max() / sizeof(float)) {
            throw std::invalid_argument("Hi-Z target dimensions exceed the supported buffer size");
        }
        width = targetWidth;
        height = targetHeight;
        Uint64 totalPixels = 0;
        Uint32 levelWidth = width;
        Uint32 levelHeight = height;
        while (true) {
            totalPixels += static_cast<Uint64>(levelWidth) * levelHeight;
            if (levelWidth == 1 && levelHeight == 1) {
                break;
            }
            levelWidth = (levelWidth + 1U) / 2U;
            levelHeight = (levelHeight + 1U) / 2U;
        }
        const Uint64 requiredPyramidBytes = totalPixels * sizeof(float);
        const Uint64 requiredCandidateBytes = candidateCount * sizeof(CandidateData);
        const Uint64 requiredDrawBytes = drawCount * sizeof(DrawData);
        const Uint64 requiredArgumentBytes =
            drawCount * DILIGENT_HIZ_INDIRECT_ARGUMENT_STRIDE_BYTES;
        if (requiredPyramidBytes > std::numeric_limits<Uint32>::max() ||
            requiredCandidateBytes > std::numeric_limits<Uint32>::max() ||
            requiredDrawBytes > std::numeric_limits<Uint32>::max() ||
            requiredArgumentBytes > std::numeric_limits<Uint32>::max()) {
            throw std::invalid_argument("Hi-Z resources exceed the supported buffer size");
        }

        if (pyramidBytes < requiredPyramidBytes) {
            BufferDesc desc;
            desc.Name = "OpenBus Hi-Z pyramid";
            desc.Size = requiredPyramidBytes;
            desc.BindFlags = BIND_UNORDERED_ACCESS;
            desc.Mode = BUFFER_MODE_RAW;
            desc.ElementByteStride = sizeof(float);
            device->CreateBuffer(desc, nullptr, &pyramid);
            if (!pyramid) {
                throw std::runtime_error("Failed to create Hi-Z pyramid buffer");
            }
            pyramidUav = pyramid->GetDefaultView(BUFFER_VIEW_UNORDERED_ACCESS);
            if (!pyramidUav) {
                throw std::runtime_error("Failed to create Hi-Z pyramid UAV");
            }
            pyramidBytes = requiredPyramidBytes;
            setBufferVariable(copyDepthPass, SHADER_TYPE_COMPUTE, "Pyramid", pyramidUav);
            setBufferVariable(reduceDepthPass, SHADER_TYPE_COMPUTE, "Pyramid", pyramidUav);
            setBufferVariable(cullPass, SHADER_TYPE_COMPUTE, "Pyramid", pyramidUav);
        }
        if (candidateBytes < requiredCandidateBytes) {
            BufferDesc desc;
            desc.Name = "OpenBus Hi-Z candidates";
            desc.Size = requiredCandidateBytes;
            desc.BindFlags = BIND_SHADER_RESOURCE;
            desc.Usage = USAGE_DYNAMIC;
            desc.CPUAccessFlags = CPU_ACCESS_WRITE;
            desc.Mode = BUFFER_MODE_STRUCTURED;
            desc.ElementByteStride = sizeof(CandidateData);
            device->CreateBuffer(desc, nullptr, &candidates);
            if (!candidates) {
                throw std::runtime_error("Failed to create Hi-Z candidate buffer");
            }
            candidatesSrv = candidates->GetDefaultView(BUFFER_VIEW_SHADER_RESOURCE);
            if (!candidatesSrv) {
                throw std::runtime_error("Failed to create Hi-Z candidate SRV");
            }
            candidateBytes = requiredCandidateBytes;
            setBufferVariable(cullPass, SHADER_TYPE_COMPUTE, "Candidates", candidatesSrv);
        }
        if (drawBytes < requiredDrawBytes) {
            BufferDesc desc;
            desc.Name = "OpenBus Hi-Z draw counts";
            desc.Size = requiredDrawBytes;
            desc.BindFlags = BIND_SHADER_RESOURCE;
            desc.Usage = USAGE_DYNAMIC;
            desc.CPUAccessFlags = CPU_ACCESS_WRITE;
            desc.Mode = BUFFER_MODE_STRUCTURED;
            desc.ElementByteStride = sizeof(DrawData);
            device->CreateBuffer(desc, nullptr, &draws);
            if (!draws) {
                throw std::runtime_error("Failed to create Hi-Z draw buffer");
            }
            drawsSrv = draws->GetDefaultView(BUFFER_VIEW_SHADER_RESOURCE);
            if (!drawsSrv) {
                throw std::runtime_error("Failed to create Hi-Z draw SRV");
            }
            drawBytes = requiredDrawBytes;
            setBufferVariable(cullPass, SHADER_TYPE_COMPUTE, "Draws", drawsSrv);
        }
        if (argumentBytes < requiredArgumentBytes) {
            BufferDesc desc;
            desc.Name = "OpenBus Hi-Z indirect draw arguments";
            desc.Size = requiredArgumentBytes;
            desc.BindFlags = BIND_UNORDERED_ACCESS | BIND_INDIRECT_DRAW_ARGS;
            desc.Mode = BUFFER_MODE_RAW;
            desc.ElementByteStride = sizeof(Uint32);
            device->CreateBuffer(desc, nullptr, &indirectArguments);
            if (!indirectArguments) {
                throw std::runtime_error("Failed to create Hi-Z indirect argument buffer");
            }
            indirectArgumentsUav = indirectArguments->GetDefaultView(BUFFER_VIEW_UNORDERED_ACCESS);
            if (!indirectArgumentsUav) {
                throw std::runtime_error("Failed to create Hi-Z indirect argument UAV");
            }
            argumentBytes = requiredArgumentBytes;
            setBufferVariable(cullPass, SHADER_TYPE_COMPUTE, "IndirectArguments",
                              indirectArgumentsUav);
        }
    }

    Diligent::IBuffer* build(Diligent::IDeviceContext& context,
                             Diligent::ITextureView& depthTexture, Diligent::Uint32 targetWidth,
                             Diligent::Uint32 targetHeight, Diligent::Uint32 sampleCount,
                             std::span<const DiligentHiZCandidateDraws> candidateInputs,
                             std::span<const DiligentHiZDraw> drawInputs) {
        using namespace Diligent;
        if (sampleCount != 1 || candidateInputs.empty() || drawInputs.empty()) {
            return nullptr;
        }
        if (static_cast<Uint64>(targetWidth) * targetHeight >
                std::numeric_limits<Uint32>::max() / sizeof(float) ||
            candidateInputs.size() > std::numeric_limits<Uint32>::max() ||
            drawInputs.size() > std::numeric_limits<Uint32>::max()) {
            throw std::invalid_argument("Hi-Z input dimensions or counts are too large");
        }

        std::vector<CandidateData> candidateData;
        candidateData.reserve(candidateInputs.size());
        std::vector<bool> drawAssigned(drawInputs.size(), false);
        for (const DiligentHiZCandidateDraws& input : candidateInputs) {
            const Uint64 endDraw = static_cast<Uint64>(input.firstDraw) + input.drawCount;
            if (endDraw > drawInputs.size()) {
                throw std::invalid_argument("Hi-Z candidate draw range exceeds the draw list");
            }
            for (Uint32 drawIndex = input.firstDraw; drawIndex < endDraw; ++drawIndex) {
                if (drawAssigned[drawIndex]) {
                    throw std::invalid_argument("Hi-Z draw belongs to multiple candidates");
                }
                drawAssigned[drawIndex] = true;
            }
            candidateData.push_back({input.bounds.left, input.bounds.top, input.bounds.right,
                                     input.bounds.bottom, input.bounds.nearestReversedDepth,
                                     input.firstDraw, input.drawCount, input.canCull ? 1U : 0U});
        }
        if (!std::all_of(drawAssigned.begin(), drawAssigned.end(),
                         [](bool assigned) { return assigned; })) {
            throw std::invalid_argument("Hi-Z draw is not assigned to a candidate");
        }

        ensureBuffers(targetWidth, targetHeight, candidateData.size(), drawInputs.size());
        updateDynamicBuffer(context, *candidates, candidateData.data(),
                            static_cast<Uint32>(candidateData.size() * sizeof(CandidateData)));
        std::vector<DrawData> drawData;
        drawData.reserve(drawInputs.size());
        for (const DiligentHiZDraw& draw : drawInputs) {
            if (draw.elementCount == 0) {
                throw std::invalid_argument("Hi-Z indirect draws require a nonzero element count");
            }
            drawData.push_back({draw.elementCount});
        }
        updateDynamicBuffer(context, *draws, drawData.data(),
                            static_cast<Uint32>(drawData.size() * sizeof(DrawData)));

        std::vector<Uint32> levelOffsets;
        Uint32 levelWidth = width;
        Uint32 levelHeight = height;
        Uint64 totalPixels = 0;
        while (true) {
            levelOffsets.push_back(static_cast<Uint32>(totalPixels));
            totalPixels += static_cast<Uint64>(levelWidth) * levelHeight;
            if (levelWidth == 1 && levelHeight == 1) {
                break;
            }
            levelWidth = (levelWidth + 1U) / 2U;
            levelHeight = (levelHeight + 1U) / 2U;
        }

        HiZParameters parameters;
        parameters.width = width;
        parameters.height = height;
        parameters.levelCount = static_cast<Uint32>(levelOffsets.size());
        parameters.destinationOffset = levelOffsets.front();
        setBufferVariable(copyDepthPass, SHADER_TYPE_COMPUTE, "DepthTexture", &depthTexture);
        dispatch(context, copyDepthPass, parameters, *this->parameters, (width + 7U) / 8U,
                 (height + 7U) / 8U);

        levelWidth = width;
        levelHeight = height;
        for (std::size_t level = 1; level < levelOffsets.size(); ++level) {
            const Uint32 nextWidth = (levelWidth + 1U) / 2U;
            const Uint32 nextHeight = (levelHeight + 1U) / 2U;
            parameters.width = nextWidth;
            parameters.height = nextHeight;
            parameters.sourceWidth = levelWidth;
            parameters.sourceHeight = levelHeight;
            parameters.sourceOffset = levelOffsets[level - 1];
            parameters.destinationOffset = levelOffsets[level];
            dispatch(context, reduceDepthPass, parameters, *this->parameters, (nextWidth + 7U) / 8U,
                     (nextHeight + 7U) / 8U);
            levelWidth = nextWidth;
            levelHeight = nextHeight;
        }

        parameters.width = width;
        parameters.height = height;
        parameters.levelCount = static_cast<Uint32>(levelOffsets.size());
        parameters.candidateCount = static_cast<Uint32>(candidateData.size());
        parameters.drawCount = static_cast<Uint32>(drawData.size());
        parameters.depthEpsilon = 1.0e-4F;
        dispatch(context, cullPass, parameters, *this->parameters,
                 (parameters.candidateCount + 63U) / 64U);
        return indirectArguments;
    }
};

DiligentHiZOcclusionGpu::DiligentHiZOcclusionGpu(Diligent::IRenderDevice& device)
    : impl_(std::make_unique<Impl>(device)) {}

DiligentHiZOcclusionGpu::~DiligentHiZOcclusionGpu() = default;

Diligent::IBuffer* DiligentHiZOcclusionGpu::buildIndirectArgs(
    Diligent::IDeviceContext& context, Diligent::ITextureView& depthTexture, Diligent::Uint32 width,
    Diligent::Uint32 height, Diligent::Uint32 sampleCount,
    std::span<const DiligentHiZCandidateDraws> candidates, std::span<const DiligentHiZDraw> draws) {
    return impl_->build(context, depthTexture, width, height, sampleCount, candidates, draws);
}

} // namespace openbus::rendering
