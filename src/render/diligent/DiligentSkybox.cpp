#include "render/diligent/DiligentSkybox.h"

#include "render/diligent/DiligentRenderUtils.h"

#include <Common/interface/RefCntAutoPtr.hpp>
#include <Graphics/GraphicsEngine/interface/Buffer.h>
#include <Graphics/GraphicsEngine/interface/DeviceContext.h>
#include <Graphics/GraphicsEngine/interface/PipelineState.h>
#include <Graphics/GraphicsEngine/interface/RenderDevice.h>
#include <Graphics/GraphicsEngine/interface/Shader.h>
#include <Graphics/GraphicsEngine/interface/ShaderResourceBinding.h>
#include <Graphics/GraphicsEngine/interface/ShaderResourceVariable.h>
#include <Graphics/GraphicsEngine/interface/TextureView.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace openbus::rendering {
namespace {

constexpr char vertexShaderSource[] = R"(
struct VertexOutput
{
    float4 Position : SV_POSITION;
    float2 PositionNdc : TEXCOORD0;
};
VertexOutput main(uint vertexId : SV_VertexID)
{
    float2 position = float2((vertexId << 1) & 2, vertexId & 2);
    VertexOutput output;
    output.PositionNdc = float2(position.x * 2.0 - 1.0, 1.0 - position.y * 2.0);
    output.Position = float4(output.PositionNdc, 0.0, 1.0);
    return output;
}
)";

constexpr char pixelShaderSource[] = R"(
cbuffer SkyParameters
{
    float4 ViewRow0;
    float4 ViewRow1;
    float4 ViewRow2;
    float4 ProjectionAndTextureMode;
    float4 SunDirectionAndEnabled;
    float4 SkyStageWeights;
};

Texture2D SkyTexture0;
Texture2D SkyTexture1;
Texture2D SkyTexture2;
SamplerState SkySampler;

float3 proceduralSky(float3 ray)
{
    float height = saturate(ray.z * 0.5 + 0.5);
    float3 horizon = float3(0.78, 0.84, 0.91);
    float3 zenith = float3(0.10, 0.38, 0.78);
    float3 color = lerp(horizon, zenith, pow(height, 0.65));
    float horizonBand = exp(-abs(ray.z) * 18.0);
    return lerp(color, float3(0.92, 0.76, 0.56), horizonBand * 0.16);
}

float4 main(float2 positionNdc : TEXCOORD0) : SV_TARGET0
{
    float3 viewRay = normalize(float3(positionNdc / ProjectionAndTextureMode.xy, -1.0));
    float3 worldRay = normalize(float3(
        dot(float3(ViewRow0.x, ViewRow1.x, ViewRow2.x), viewRay),
        dot(float3(ViewRow0.y, ViewRow1.y, ViewRow2.y), viewRay),
        dot(float3(ViewRow0.z, ViewRow1.z, ViewRow2.z), viewRay)));

    float3 skyColor;
    float textureMode = ProjectionAndTextureMode.z;
    if (textureMode > 2.5)
    {
        float2 uv = float2(atan2(worldRay.y, worldRay.x) * 0.1591549431 + 0.5,
                           0.5 - asin(clamp(worldRay.z, -1.0, 1.0)) * 0.3183098862);
        skyColor = float3(0.0, 0.0, 0.0);
        if (SkyStageWeights.x > 0.0)
            skyColor += SkyTexture0.Sample(SkySampler, uv).rgb * SkyStageWeights.x;
        if (SkyStageWeights.y > 0.0)
            skyColor += SkyTexture1.Sample(SkySampler, uv).rgb * SkyStageWeights.y;
        if (SkyStageWeights.z > 0.0)
            skyColor += SkyTexture2.Sample(SkySampler, uv).rgb * SkyStageWeights.z;
    }
    else if (textureMode > 0.5)
    {
        float2 uv = float2(atan2(worldRay.y, worldRay.x) * 0.1591549431 + 0.5,
                           0.5 - asin(clamp(worldRay.z, -1.0, 1.0)) * 0.3183098862);
        skyColor = SkyTexture0.Sample(SkySampler, uv).rgb;
    }
    else
    {
        skyColor = proceduralSky(worldRay);
    }

    if (SunDirectionAndEnabled.w > 0.5)
    {
        float sunCosine = dot(worldRay, SunDirectionAndEnabled.xyz);
        if (sunCosine > 0.985)
        {
            float disk = smoothstep(0.99988, 0.99994, sunCosine);
            float halo = smoothstep(0.985, 0.9997, sunCosine) * 0.24;
            skyColor = skyColor * (1.0 - halo * 0.45)
                     + float3(1.0, 0.84, 0.53) * halo
                     + float3(1.0, 0.91, 0.72) * disk;
        }
    }

    return float4(skyColor, 1.0);
}
)";

struct alignas(16) SkyParameters {
    std::array<float, 4> viewRow0;
    std::array<float, 4> viewRow1;
    std::array<float, 4> viewRow2;
    std::array<float, 4> projectionAndTextureMode;
    std::array<float, 4> sunDirectionAndEnabled;
    std::array<float, 4> stageWeights;
};

static_assert(sizeof(SkyParameters) == sizeof(float) * 24);

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

} // namespace

struct DiligentSkybox::Impl {
    Diligent::RefCntAutoPtr<Diligent::IRenderDevice> device;
    Diligent::RefCntAutoPtr<Diligent::IPipelineState> pipeline;
    Diligent::RefCntAutoPtr<Diligent::IShaderResourceBinding> bindings;
    Diligent::RefCntAutoPtr<Diligent::IBuffer> parameters;

    explicit Impl(Diligent::IRenderDevice& renderDevice) : device(&renderDevice) {
        using namespace Diligent;
        auto vertexShader = diligent_detail::createShader(renderDevice, SHADER_TYPE_VERTEX,
                                                          "OpenBus skybox VS", vertexShaderSource);
        auto pixelShader = diligent_detail::createShader(renderDevice, SHADER_TYPE_PIXEL,
                                                         "OpenBus skybox PS", pixelShaderSource);

        GraphicsPipelineStateCreateInfo info;
        info.PSODesc.Name = "OpenBus directional skybox";
        info.PSODesc.PipelineType = PIPELINE_TYPE_GRAPHICS;
        const ShaderResourceVariableDesc variables[] = {
            {SHADER_TYPE_PIXEL, "SkyTexture0", SHADER_RESOURCE_VARIABLE_TYPE_DYNAMIC},
            {SHADER_TYPE_PIXEL, "SkyTexture1", SHADER_RESOURCE_VARIABLE_TYPE_DYNAMIC},
            {SHADER_TYPE_PIXEL, "SkyTexture2", SHADER_RESOURCE_VARIABLE_TYPE_DYNAMIC},
        };
        info.PSODesc.ResourceLayout.Variables = variables;
        info.PSODesc.ResourceLayout.NumVariables = static_cast<Uint32>(std::size(variables));
        SamplerDesc skySampler;
        skySampler.AddressU = TEXTURE_ADDRESS_WRAP;
        skySampler.AddressV = TEXTURE_ADDRESS_CLAMP;
        skySampler.MinFilter = FILTER_TYPE_LINEAR;
        skySampler.MagFilter = FILTER_TYPE_LINEAR;
        skySampler.MipFilter = FILTER_TYPE_LINEAR;
        const ImmutableSamplerDesc immutableSampler{SHADER_TYPE_PIXEL, "SkySampler", skySampler};
        info.PSODesc.ResourceLayout.ImmutableSamplers = &immutableSampler;
        info.PSODesc.ResourceLayout.NumImmutableSamplers = 1;
        info.GraphicsPipeline.NumRenderTargets = 1;
        info.GraphicsPipeline.RTVFormats[0] = TEX_FORMAT_RGBA8_UNORM;
        info.GraphicsPipeline.DSVFormat = TEX_FORMAT_D32_FLOAT;
        info.GraphicsPipeline.PrimitiveTopology = PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        info.GraphicsPipeline.RasterizerDesc.CullMode = CULL_MODE_NONE;
        info.GraphicsPipeline.DepthStencilDesc.DepthEnable = False;
        info.GraphicsPipeline.DepthStencilDesc.DepthWriteEnable = False;
        info.pVS = vertexShader;
        info.pPS = pixelShader;
        renderDevice.CreateGraphicsPipelineState(info, &pipeline);
        require(static_cast<bool>(pipeline), "Failed to create Diligent skybox pipeline");

        BufferDesc bufferInfo;
        bufferInfo.Name = "OpenBus skybox parameters";
        bufferInfo.Size = sizeof(SkyParameters);
        bufferInfo.Usage = USAGE_DYNAMIC;
        bufferInfo.BindFlags = BIND_UNIFORM_BUFFER;
        bufferInfo.CPUAccessFlags = CPU_ACCESS_WRITE;
        renderDevice.CreateBuffer(bufferInfo, nullptr, &parameters);
        require(static_cast<bool>(parameters), "Failed to create Diligent skybox parameters");
        auto* parameterVariable =
            pipeline->GetStaticVariableByName(SHADER_TYPE_PIXEL, "SkyParameters");
        require(parameterVariable != nullptr, "Diligent skybox parameter binding is missing");
        parameterVariable->Set(parameters);
        pipeline->CreateShaderResourceBinding(&bindings, true);
        require(static_cast<bool>(bindings), "Failed to create Diligent skybox bindings");
    }
};

DiligentSkybox::DiligentSkybox(Diligent::IRenderDevice& device)
    : impl_(std::make_unique<Impl>(device)) {}

DiligentSkybox::~DiligentSkybox() = default;

void DiligentSkybox::draw(Diligent::IDeviceContext& context, const Matrix4& view,
                          const Matrix4& projection,
                          const std::array<Diligent::ITextureView*, 3>& textures,
                          const std::array<double, 3>& stageWeights,
                          const std::array<double, 3>& sunDirection, bool useStages,
                          bool hasSkyTexture) {
    if (!std::all_of(view.begin(), view.end(), [](double value) { return std::isfinite(value); }) ||
        !std::all_of(projection.begin(), projection.end(),
                     [](double value) { return std::isfinite(value); }) ||
        projection[0] == 0.0 || projection[5] == 0.0 ||
        !std::all_of(sunDirection.begin(), sunDirection.end(),
                     [](double value) { return std::isfinite(value); }) ||
        !std::all_of(stageWeights.begin(), stageWeights.end(),
                     [](double value) { return std::isfinite(value) && value >= 0.0; })) {
        throw std::invalid_argument("Diligent skybox camera, sun, or stage weights are invalid");
    }
    if (std::any_of(textures.begin(), textures.end(),
                    [](const auto* texture) { return texture == nullptr; })) {
        throw std::invalid_argument("Diligent skybox textures must be valid views");
    }

    const double sunLength = std::hypot(sunDirection[0], sunDirection[1], sunDirection[2]);
    if (sunLength <= 1.0e-8) {
        throw std::invalid_argument("Diligent skybox sun direction must be non-zero");
    }
    const auto rows = diligent_detail::matrixRows(view);
    const auto normalizedSun = std::array<double, 3>{
        sunDirection[0] / sunLength, sunDirection[1] / sunLength, sunDirection[2] / sunLength};
    const float textureMode = useStages ? 3.0F : hasSkyTexture ? 1.0F : 0.0F;
    const SkyParameters values{
        {rows[0], rows[1], rows[2], rows[3]},
        {rows[4], rows[5], rows[6], rows[7]},
        {rows[8], rows[9], rows[10], rows[11]},
        {static_cast<float>(projection[0]), static_cast<float>(projection[5]), textureMode, 0.0F},
        {static_cast<float>(normalizedSun[0]), static_cast<float>(normalizedSun[1]),
         static_cast<float>(normalizedSun[2]), normalizedSun[2] > 0.0 ? 1.0F : 0.0F},
        {static_cast<float>(stageWeights[0]), static_cast<float>(stageWeights[1]),
         static_cast<float>(stageWeights[2]), 0.0F}};

    for (std::size_t index = 0; index < textures.size(); ++index) {
        const char* names[] = {"SkyTexture0", "SkyTexture1", "SkyTexture2"};
        auto* variable =
            impl_->bindings->GetVariableByName(Diligent::SHADER_TYPE_PIXEL, names[index]);
        require(variable != nullptr, "Diligent skybox texture binding is missing");
        variable->Set(textures[index]);
    }
    void* mapped = nullptr;
    context.MapBuffer(impl_->parameters, Diligent::MAP_WRITE, Diligent::MAP_FLAG_DISCARD, mapped);
    require(mapped != nullptr, "Failed to map Diligent skybox parameters");
    std::memcpy(mapped, &values, sizeof(values));
    context.UnmapBuffer(impl_->parameters, Diligent::MAP_WRITE);

    context.SetPipelineState(impl_->pipeline);
    context.CommitShaderResources(impl_->bindings,
                                  Diligent::RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
    Diligent::DrawAttribs attributes;
    attributes.NumVertices = 3;
    context.Draw(attributes);
}

} // namespace openbus::rendering
