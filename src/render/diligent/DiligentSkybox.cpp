#include "render/diligent/DiligentSkybox.h"

#include "assets/XLoader.h"
#include "render/diligent/DiligentRenderUtils.h"
#include "render/math/MatrixMath.h"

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
#include <cstddef>
#include <cstring>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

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

constexpr char nativeVertexShaderSource[] = R"(
cbuffer SkyParameters
{
    float4 ViewRow0;
    float4 ViewRow1;
    float4 ViewRow2;
    float4 ProjectionAndTextureMode;
    float4 SunDirectionAndEnabled;
    float4 SkyStageWeights;
    float4 MoonDirectionAndVisibility;
    float4 MoonPhaseAndAngularRadius;
    float4 SkyMvpRow0;
    float4 SkyMvpRow1;
    float4 SkyMvpRow2;
    float4 SkyMvpRow3;
};

struct VertexInput
{
    float3 Position : ATTRIB0;
    float2 TexCoord : ATTRIB1;
};
struct VertexOutput
{
    float4 Position : SV_POSITION;
    float2 TexCoord : TEXCOORD0;
    float3 WorldRay : TEXCOORD1;
};
VertexOutput main(VertexInput input)
{
    float4 position = float4(input.Position, 1.0);
    VertexOutput output;
    output.Position = float4(
        dot(SkyMvpRow0, position),
        dot(SkyMvpRow1, position),
        dot(SkyMvpRow2, position),
        dot(SkyMvpRow3, position));
    output.TexCoord = input.TexCoord;
    output.WorldRay = normalize(input.Position);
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
    float4 MoonDirectionAndVisibility;
    float4 MoonPhaseAndAngularRadius;
};

Texture2D SkyTexture0;
Texture2D SkyTexture1;
Texture2D SkyTexture2;
Texture2D MoonTexture;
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

float2 skyTextureCoordinates(float3 ray)
{
    float elevation = asin(clamp(ray.z, 0.0, 1.0));
    return float2(atan2(ray.y, ray.x) * 0.1591549431 + 0.5,
                  1.0 - elevation * 0.6366197724);
}

float3 addMoon(float3 skyColor, float3 worldRay)
{
    if (MoonDirectionAndVisibility.w < 0.5)
        return skyColor;
    float3 moonDirection = normalize(MoonDirectionAndVisibility.xyz);
    float moonCosine = dot(worldRay, moonDirection);
    float angularRadius = MoonPhaseAndAngularRadius.y;
    if (moonCosine <= cos(angularRadius))
        return skyColor;
    float3 right = cross(float3(0.0, 0.0, 1.0), moonDirection);
    if (dot(right, right) < 0.000001)
        right = float3(1.0, 0.0, 0.0);
    right = normalize(right);
    float3 up = normalize(cross(moonDirection, right));
    float2 disk = float2(dot(worldRay, right), dot(worldRay, up)) / sin(angularRadius);
    float radiusSquared = dot(disk, disk);
    float edge = 1.0 - smoothstep(0.94, 1.0, radiusSquared);
    float3 surfaceNormal =
        normalize(right * disk.x + up * disk.y -
                  moonDirection * sqrt(max(1.0 - radiusSquared, 0.0)));
    float illuminated = smoothstep(-0.12, 0.12,
                                   dot(surfaceNormal, normalize(SunDirectionAndEnabled.xyz)));
    float2 uv = float2(disk.x * 0.5 + 0.5, 0.5 - disk.y * 0.5);
    float3 albedo = MoonTexture.Sample(SkySampler, uv).rgb;
    float nightVisibility = SunDirectionAndEnabled.w > 0.5 ? 0.18 : 0.85;
    float brightness = nightVisibility * sqrt(MoonPhaseAndAngularRadius.x);
    return skyColor + albedo * illuminated * edge * brightness;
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
        float2 uv = skyTextureCoordinates(worldRay);
        uv.x -= ProjectionAndTextureMode.w;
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
        float2 uv = skyTextureCoordinates(worldRay);
        uv.x -= ProjectionAndTextureMode.w;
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

    return float4(addMoon(skyColor, worldRay), 1.0);
}
)";

constexpr char nativePixelShaderSource[] = R"(
cbuffer SkyParameters
{
    float4 ViewRow0;
    float4 ViewRow1;
    float4 ViewRow2;
    float4 ProjectionAndTextureMode;
    float4 SunDirectionAndEnabled;
    float4 SkyStageWeights;
    float4 MoonDirectionAndVisibility;
    float4 MoonPhaseAndAngularRadius;
    float4 SkyMvpRow0;
    float4 SkyMvpRow1;
    float4 SkyMvpRow2;
    float4 SkyMvpRow3;
};

Texture2D SkyTexture0;
Texture2D SkyTexture1;
Texture2D SkyTexture2;
Texture2D MoonTexture;
SamplerState SkySampler;

struct PixelInput
{
    float4 Position : SV_POSITION;
    float2 TexCoord : TEXCOORD0;
    float3 WorldRay : TEXCOORD1;
};
float4 main(PixelInput input) : SV_TARGET0
{
    float2 uv = input.TexCoord;
    uv.x -= ProjectionAndTextureMode.w;
    float3 skyColor;
    if (ProjectionAndTextureMode.z > 2.5)
    {
        skyColor = float3(0.0, 0.0, 0.0);
        if (SkyStageWeights.x > 0.0)
            skyColor += SkyTexture0.Sample(SkySampler, uv).rgb * SkyStageWeights.x;
        if (SkyStageWeights.y > 0.0)
            skyColor += SkyTexture1.Sample(SkySampler, uv).rgb * SkyStageWeights.y;
        if (SkyStageWeights.z > 0.0)
            skyColor += SkyTexture2.Sample(SkySampler, uv).rgb * SkyStageWeights.z;
    }
    else
    {
        skyColor = SkyTexture0.Sample(SkySampler, uv).rgb;
    }

    float3 worldRay = normalize(input.WorldRay);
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
    if (MoonDirectionAndVisibility.w > 0.5)
    {
        float3 moonDirection = normalize(MoonDirectionAndVisibility.xyz);
        float moonCosine = dot(worldRay, moonDirection);
        float angularRadius = MoonPhaseAndAngularRadius.y;
        if (moonCosine > cos(angularRadius))
        {
            float3 right = cross(float3(0.0, 0.0, 1.0), moonDirection);
            if (dot(right, right) < 0.000001)
                right = float3(1.0, 0.0, 0.0);
            right = normalize(right);
            float3 up = normalize(cross(moonDirection, right));
            float2 disk = float2(dot(worldRay, right), dot(worldRay, up)) /
                          sin(angularRadius);
            float radiusSquared = dot(disk, disk);
            float edge = 1.0 - smoothstep(0.94, 1.0, radiusSquared);
            float3 surfaceNormal =
                normalize(right * disk.x + up * disk.y -
                          moonDirection * sqrt(max(1.0 - radiusSquared, 0.0)));
            float illuminated =
                smoothstep(-0.12, 0.12,
                           dot(surfaceNormal, normalize(SunDirectionAndEnabled.xyz)));
            float2 uv = float2(disk.x * 0.5 + 0.5, 0.5 - disk.y * 0.5);
            float3 albedo = MoonTexture.Sample(SkySampler, uv).rgb;
            float nightVisibility = SunDirectionAndEnabled.w > 0.5 ? 0.18 : 0.85;
            float brightness = nightVisibility * sqrt(MoonPhaseAndAngularRadius.x);
            skyColor += albedo * illuminated * edge * brightness;
        }
    }
    return float4(skyColor, 1.0);
}
)";

struct SkyMeshVertex {
    float x;
    float y;
    float z;
    float u;
    float v;
};

struct alignas(16) SkyParameters {
    std::array<float, 4> viewRow0;
    std::array<float, 4> viewRow1;
    std::array<float, 4> viewRow2;
    std::array<float, 4> projectionAndTextureMode;
    std::array<float, 4> sunDirectionAndEnabled;
    std::array<float, 4> stageWeights;
    std::array<float, 4> moonDirectionAndVisibility;
    std::array<float, 4> moonPhaseAndAngularRadius;
    std::array<float, 4> skyMvpRow0;
    std::array<float, 4> skyMvpRow1;
    std::array<float, 4> skyMvpRow2;
    std::array<float, 4> skyMvpRow3;
};

static_assert(sizeof(SkyMeshVertex) == sizeof(float) * 5);
static_assert(sizeof(SkyParameters) == sizeof(float) * 48);

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

float toSkyFloat(double value, const char* fieldName) {
    const float converted = static_cast<float>(value);
    if (!std::isfinite(value) || !std::isfinite(converted)) {
        throw std::invalid_argument(std::string("OMSI skybox has invalid ") + fieldName);
    }
    return converted;
}

std::vector<SkyMeshVertex> makeSkyboxVertices(const ParsedObj& model) {
    if (model.triangles.empty() || model.texCoords.empty()) {
        throw std::invalid_argument("OMSI skybox mesh requires triangles with texture coordinates");
    }
    if (model.triangles.size() > std::numeric_limits<Diligent::Uint32>::max() / 3) {
        throw std::length_error("OMSI skybox mesh exceeds Diligent's vertex limit");
    }

    std::vector<SkyMeshVertex> vertices;
    vertices.reserve(model.triangles.size() * 3);
    for (const ObjTriangle& triangle : model.triangles) {
        for (const ObjIndex& index : triangle.indices) {
            if (index.position <= 0 ||
                static_cast<std::size_t>(index.position) > model.positions.size() ||
                index.texCoord <= 0 ||
                static_cast<std::size_t>(index.texCoord) > model.texCoords.size()) {
                throw std::invalid_argument("OMSI skybox mesh has an invalid vertex index");
            }
            const ObjPosition& position =
                model.positions[static_cast<std::size_t>(index.position - 1)];
            const ObjTexCoord& texCoord =
                model.texCoords[static_cast<std::size_t>(index.texCoord - 1)];
            // XLoader normalizes X UVs; restore DirectX V for native skybox sampling.
            vertices.push_back(
                {toSkyFloat(position.y, "X position"), toSkyFloat(-position.x, "Y position"),
                 toSkyFloat(position.z, "Z position"), toSkyFloat(texCoord.u, "texture U"),
                 toSkyFloat(1.0 - texCoord.v, "texture V")});
        }
    }
    return vertices;
}

} // namespace

struct DiligentSkybox::Impl {
    Diligent::RefCntAutoPtr<Diligent::IRenderDevice> device;
    Diligent::RefCntAutoPtr<Diligent::IPipelineState> pipeline;
    Diligent::RefCntAutoPtr<Diligent::IPipelineState> nativePipeline;
    Diligent::RefCntAutoPtr<Diligent::IShaderResourceBinding> bindings;
    Diligent::RefCntAutoPtr<Diligent::IShaderResourceBinding> nativeBindings;
    Diligent::RefCntAutoPtr<Diligent::IBuffer> parameters;
    Diligent::RefCntAutoPtr<Diligent::IBuffer> nativeVertices;
    Diligent::Uint32 nativeVertexCount = 0;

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
            {SHADER_TYPE_PIXEL, "MoonTexture", SHADER_RESOURCE_VARIABLE_TYPE_DYNAMIC},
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

        auto nativeVertexShader = diligent_detail::createShader(
            renderDevice, SHADER_TYPE_VERTEX, "OpenBus native skybox VS", nativeVertexShaderSource);
        auto nativePixelShader = diligent_detail::createShader(
            renderDevice, SHADER_TYPE_PIXEL, "OpenBus native skybox PS", nativePixelShaderSource);
        GraphicsPipelineStateCreateInfo nativeInfo;
        nativeInfo.PSODesc.Name = "OpenBus OMSI helper skybox";
        nativeInfo.PSODesc.PipelineType = PIPELINE_TYPE_GRAPHICS;
        nativeInfo.PSODesc.ResourceLayout.Variables = variables;
        nativeInfo.PSODesc.ResourceLayout.NumVariables = static_cast<Uint32>(std::size(variables));
        SamplerDesc nativeSampler = skySampler;
        nativeSampler.AddressV = TEXTURE_ADDRESS_WRAP;
        const ImmutableSamplerDesc nativeImmutableSampler{SHADER_TYPE_PIXEL, "SkySampler",
                                                          nativeSampler};
        nativeInfo.PSODesc.ResourceLayout.ImmutableSamplers = &nativeImmutableSampler;
        nativeInfo.PSODesc.ResourceLayout.NumImmutableSamplers = 1;
        nativeInfo.GraphicsPipeline.NumRenderTargets = 1;
        nativeInfo.GraphicsPipeline.RTVFormats[0] = TEX_FORMAT_RGBA8_UNORM;
        nativeInfo.GraphicsPipeline.DSVFormat = TEX_FORMAT_D32_FLOAT;
        nativeInfo.GraphicsPipeline.PrimitiveTopology = PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        nativeInfo.GraphicsPipeline.RasterizerDesc.CullMode = CULL_MODE_NONE;
        nativeInfo.GraphicsPipeline.DepthStencilDesc.DepthEnable = False;
        nativeInfo.GraphicsPipeline.DepthStencilDesc.DepthWriteEnable = False;
        const LayoutElement nativeLayout[] = {
            {0, 0, 3, VT_FLOAT32, False, offsetof(SkyMeshVertex, x), sizeof(SkyMeshVertex)},
            {1, 0, 2, VT_FLOAT32, False, offsetof(SkyMeshVertex, u), sizeof(SkyMeshVertex)},
        };
        nativeInfo.GraphicsPipeline.InputLayout.LayoutElements = nativeLayout;
        nativeInfo.GraphicsPipeline.InputLayout.NumElements =
            static_cast<Uint32>(std::size(nativeLayout));
        nativeInfo.pVS = nativeVertexShader;
        nativeInfo.pPS = nativePixelShader;
        renderDevice.CreateGraphicsPipelineState(nativeInfo, &nativePipeline);
        require(static_cast<bool>(nativePipeline),
                "Failed to create Diligent native skybox pipeline");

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
        auto* nativeVertexParameter =
            nativePipeline->GetStaticVariableByName(SHADER_TYPE_VERTEX, "SkyParameters");
        require(nativeVertexParameter != nullptr,
                "Diligent native skybox vertex parameters are missing");
        nativeVertexParameter->Set(parameters);
        auto* nativePixelParameter =
            nativePipeline->GetStaticVariableByName(SHADER_TYPE_PIXEL, "SkyParameters");
        require(nativePixelParameter != nullptr,
                "Diligent native skybox pixel parameters are missing");
        nativePixelParameter->Set(parameters);
        pipeline->CreateShaderResourceBinding(&bindings, true);
        require(static_cast<bool>(bindings), "Failed to create Diligent skybox bindings");
        nativePipeline->CreateShaderResourceBinding(&nativeBindings, true);
        require(static_cast<bool>(nativeBindings),
                "Failed to create Diligent native skybox bindings");
    }
};

DiligentSkybox::DiligentSkybox(Diligent::IRenderDevice& device)
    : impl_(std::make_unique<Impl>(device)) {}

DiligentSkybox::~DiligentSkybox() = default;

void DiligentSkybox::loadNativeGeometry(const std::filesystem::path& path) {
    const std::shared_ptr<ParsedObj> model = XLoader::parse(path);
    const std::vector<SkyMeshVertex> vertices = makeSkyboxVertices(*model);
    if (vertices.size() > std::numeric_limits<Diligent::Uint32>::max()) {
        throw std::length_error("OMSI skybox mesh exceeds Diligent's vertex limit");
    }

    Diligent::BufferDesc description;
    description.Name = "OpenBus OMSI skybox vertices";
    description.Size = static_cast<Diligent::Uint64>(vertices.size() * sizeof(SkyMeshVertex));
    description.Usage = Diligent::USAGE_IMMUTABLE;
    description.BindFlags = Diligent::BIND_VERTEX_BUFFER;
    Diligent::BufferData data;
    data.pData = vertices.data();
    data.DataSize = description.Size;
    Diligent::RefCntAutoPtr<Diligent::IBuffer> newVertices;
    impl_->device->CreateBuffer(description, &data, &newVertices);
    require(static_cast<bool>(newVertices), "Failed to upload OMSI skybox mesh");
    impl_->nativeVertices = std::move(newVertices);
    impl_->nativeVertexCount = static_cast<Diligent::Uint32>(vertices.size());
}

void DiligentSkybox::clearNativeGeometry() noexcept {
    impl_->nativeVertices.Release();
    impl_->nativeVertexCount = 0;
}

void DiligentSkybox::draw(Diligent::IDeviceContext& context, const Matrix4& view,
                          const Matrix4& projection,
                          const std::array<Diligent::ITextureView*, 3>& textures,
                          const std::array<double, 3>& stageWeights,
                          const std::array<double, 3>& sunDirection,
                          const std::array<double, 3>& moonDirection,
                          double moonIlluminatedFraction, Diligent::ITextureView* moonTexture,
                          bool useStages, bool hasSkyTexture) {
    if (!std::all_of(view.begin(), view.end(), [](double value) { return std::isfinite(value); }) ||
        !std::all_of(projection.begin(), projection.end(),
                     [](double value) { return std::isfinite(value); }) ||
        projection[0] == 0.0 || projection[5] == 0.0 ||
        !std::all_of(sunDirection.begin(), sunDirection.end(),
                     [](double value) { return std::isfinite(value); }) ||
        !std::all_of(moonDirection.begin(), moonDirection.end(),
                     [](double value) { return std::isfinite(value); }) ||
        !std::isfinite(moonIlluminatedFraction) || moonIlluminatedFraction < 0.0 ||
        moonIlluminatedFraction > 1.0 ||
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
    const double moonLength = std::hypot(moonDirection[0], moonDirection[1], moonDirection[2]);
    if (moonIlluminatedFraction > 0.0 && moonLength <= 1.0e-8) {
        throw std::invalid_argument("Diligent skybox moon direction must be non-zero");
    }
    const auto rows = diligent_detail::matrixRows(view);
    Matrix4 cameraCenteredView = view;
    cameraCenteredView[12] = 0.0;
    cameraCenteredView[13] = 0.0;
    cameraCenteredView[14] = 0.0;
    const auto skyMvpRows =
        diligent_detail::matrixRows(multiplyMatrix4(projection, cameraCenteredView));
    const auto normalizedSun = std::array<double, 3>{
        sunDirection[0] / sunLength, sunDirection[1] / sunLength, sunDirection[2] / sunLength};
    const auto normalizedMoon =
        moonLength > 1.0e-8
            ? std::array<double, 3>{moonDirection[0] / moonLength, moonDirection[1] / moonLength,
                                    moonDirection[2] / moonLength}
            : std::array<double, 3>{0.0, 0.0, 1.0};
    const float skyTextureRotation = static_cast<float>(
        -std::atan2(normalizedSun[1], normalizedSun[0]) / (2.0 * std::numbers::pi_v<double>));
    constexpr double moonAngularRadiusRadians = 0.00465;
    const bool moonVisible =
        moonTexture != nullptr && normalizedMoon[2] > 0.0 && moonIlluminatedFraction > 0.01;
    const float textureMode = useStages ? 3.0F : hasSkyTexture ? 1.0F : 0.0F;
    const SkyParameters values{
        {rows[0], rows[1], rows[2], rows[3]},
        {rows[4], rows[5], rows[6], rows[7]},
        {rows[8], rows[9], rows[10], rows[11]},
        {static_cast<float>(projection[0]), static_cast<float>(projection[5]), textureMode,
         skyTextureRotation},
        {static_cast<float>(normalizedSun[0]), static_cast<float>(normalizedSun[1]),
         static_cast<float>(normalizedSun[2]), normalizedSun[2] > 0.0 ? 1.0F : 0.0F},
        {static_cast<float>(stageWeights[0]), static_cast<float>(stageWeights[1]),
         static_cast<float>(stageWeights[2]), 0.0F},
        {static_cast<float>(normalizedMoon[0]), static_cast<float>(normalizedMoon[1]),
         static_cast<float>(normalizedMoon[2]), moonVisible ? 1.0F : 0.0F},
        {static_cast<float>(moonIlluminatedFraction), static_cast<float>(moonAngularRadiusRadians),
         0.0F, 0.0F},
        {skyMvpRows[0], skyMvpRows[1], skyMvpRows[2], skyMvpRows[3]},
        {skyMvpRows[4], skyMvpRows[5], skyMvpRows[6], skyMvpRows[7]},
        {skyMvpRows[8], skyMvpRows[9], skyMvpRows[10], skyMvpRows[11]},
        {skyMvpRows[12], skyMvpRows[13], skyMvpRows[14], skyMvpRows[15]}};

    const bool drawNativeMesh = impl_->nativeVertices && hasSkyTexture;
    Diligent::IShaderResourceBinding& activeBindings =
        drawNativeMesh ? *impl_->nativeBindings : *impl_->bindings;
    for (std::size_t index = 0; index < textures.size(); ++index) {
        const char* names[] = {"SkyTexture0", "SkyTexture1", "SkyTexture2"};
        auto* variable =
            activeBindings.GetVariableByName(Diligent::SHADER_TYPE_PIXEL, names[index]);
        require(variable != nullptr, "Diligent skybox texture binding is missing");
        variable->Set(textures[index]);
    }
    auto* moonTextureVariable =
        activeBindings.GetVariableByName(Diligent::SHADER_TYPE_PIXEL, "MoonTexture");
    require(moonTextureVariable != nullptr, "Diligent skybox moon texture binding is missing");
    moonTextureVariable->Set(moonTexture != nullptr ? moonTexture : textures[0]);
    void* mapped = nullptr;
    context.MapBuffer(impl_->parameters, Diligent::MAP_WRITE, Diligent::MAP_FLAG_DISCARD, mapped);
    require(mapped != nullptr, "Failed to map Diligent skybox parameters");
    std::memcpy(mapped, &values, sizeof(values));
    context.UnmapBuffer(impl_->parameters, Diligent::MAP_WRITE);

    if (drawNativeMesh) {
        context.SetPipelineState(impl_->nativePipeline);
        context.CommitShaderResources(impl_->nativeBindings,
                                      Diligent::RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
        Diligent::IBuffer* vertexBuffer = impl_->nativeVertices;
        const Diligent::Uint64 offset = 0;
        context.SetVertexBuffers(0, 1, &vertexBuffer, &offset,
                                 Diligent::RESOURCE_STATE_TRANSITION_MODE_TRANSITION,
                                 Diligent::SET_VERTEX_BUFFERS_FLAG_RESET);
        Diligent::DrawAttribs attributes;
        attributes.NumVertices = impl_->nativeVertexCount;
        context.Draw(attributes);
    } else {
        context.SetPipelineState(impl_->pipeline);
        context.CommitShaderResources(impl_->bindings,
                                      Diligent::RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
        Diligent::DrawAttribs attributes;
        attributes.NumVertices = 3;
        context.Draw(attributes);
    }
}

} // namespace openbus::rendering
