#include "render/diligent/DiligentWeatherClouds.h"

#include "core/WeatherOptics.h"
#include "core/WeatherState.h"
#include "render/diligent/DiligentRenderUtils.h"

#include <Common/interface/RefCntAutoPtr.hpp>
#include <Graphics/GraphicsEngine/interface/Buffer.h>
#include <Graphics/GraphicsEngine/interface/DeviceContext.h>
#include <Graphics/GraphicsEngine/interface/PipelineState.h>
#include <Graphics/GraphicsEngine/interface/RenderDevice.h>
#include <Graphics/GraphicsEngine/interface/Shader.h>
#include <Graphics/GraphicsEngine/interface/ShaderResourceVariable.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>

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

constexpr char pixelShaderCommon[] = R"(
cbuffer CloudParameters
{
    float4 ViewRow0;
    float4 ViewRow1;
    float4 ViewRow2;
    float4 ProjectionAndFog;          // xy projection scale, z fog density, w fog layer top
    float4 CloudOriginHeightStyle;    // xy wind-advected origin, z layer base above camera, w type
    float4 CloudBrightnessBackground; // x brightness, yzw fog colour
    float4 FogCameraAndWorldUpX;      // x camera height above ground, yzw world up in view space
    float4 SunDirectionSteps;         // xyz world sun direction, w ray-march steps (0 = flat)
    float4 SunColorCoverage;          // rgb direct sun radiance, w sky coverage
    float4 AmbientColorThickness;     // rgb sky ambient radiance, w layer thickness
    float4 CloudTimeExtinction;       // x seconds, y extinction, z cirrus opacity, w light steps
    float4 FogSunLobeSky;             // xyz view-space sun lobe, w sky-haze extinction
    float4 WindStratiform;            // xy wind travel direction, z stratiform deck, w has clouds
};

uint hashBits(uint x)
{
    x ^= x >> 16;
    x *= 0x7feb352du;
    x ^= x >> 15;
    x *= 0x846ca68bu;
    return x ^ (x >> 16);
}

float hashCell(int3 cell)
{
    uint3 q = asuint(cell);
    uint h = hashBits(q.x * 0x8da6b343u ^ hashBits(q.y * 0xd8163841u ^ hashBits(q.z + 0x9e3779b9u)));
    return float(h & 0x00ffffffu) / 16777216.0;
}

float valueNoise3(float3 p)
{
    float3 c = floor(p);
    float3 f = p - c;
    f = f * f * (3.0 - 2.0 * f);
    int3 i = int3(c);
    float x00 = lerp(hashCell(i), hashCell(i + int3(1, 0, 0)), f.x);
    float x10 = lerp(hashCell(i + int3(0, 1, 0)), hashCell(i + int3(1, 1, 0)), f.x);
    float x01 = lerp(hashCell(i + int3(0, 0, 1)), hashCell(i + int3(1, 0, 1)), f.x);
    float x11 = lerp(hashCell(i + int3(0, 1, 1)), hashCell(i + int3(1, 1, 1)), f.x);
    return lerp(lerp(x00, x10, f.y), lerp(x01, x11, f.y), f.z);
}

float valueNoise2(float2 p)
{
    float2 c = floor(p);
    float2 f = p - c;
    f = f * f * (3.0 - 2.0 * f);
    int3 i = int3(int2(c), 0);
    return lerp(lerp(hashCell(i), hashCell(i + int3(1, 0, 0)), f.x),
                lerp(hashCell(i + int3(0, 1, 0)), hashCell(i + int3(1, 1, 0)), f.x), f.y);
}

float fbm2(float2 p, int octaves)
{
    float sum = 0.0;
    float amplitude = 0.5333;
    for (int octave = 0; octave < octaves; ++octave)
    {
        sum += amplitude * valueNoise2(p);
        p = p * 2.03 + float2(17.1, 9.7);
        amplitude *= 0.5;
    }
    return sum;
}

// Henyey-Greenstein phase normalised so that isotropic scattering is 1.
float phaseHG(float cosine, float g)
{
    float g2 = g * g;
    return (1.0 - g2) / pow(max(1.0 + g2 - 2.0 * g * cosine, 1.0e-4), 1.5);
}

float fogTransmission(float3 viewPosition)
{
    float fraction = 1.0;
    float layerHeight = ProjectionAndFog.w;
    if (layerHeight >= 0.0)
    {
        float3 worldUp = FogCameraAndWorldUpX.yzw;
        float deltaHeight = dot(worldUp, viewPosition);
        float start = FogCameraAndWorldUpX.x - layerHeight;
        float end = start + deltaHeight;
        if (start > 0.0 && end > 0.0)
            fraction = 0.0;
        else if ((start > 0.0) != (end > 0.0))
        {
            float crossing = abs(deltaHeight) > 1.0e-6
                                 ? clamp(-start / deltaHeight, 0.0, 1.0)
                                 : 0.0;
            fraction = start > 0.0 ? crossing : 1.0 - crossing;
        }
    }
    return exp(-ProjectionAndFog.z * length(viewPosition) * fraction);
}

// Transmission of the fog or the aerosol haze between the camera and a point at distance.
// Haze is confined to a ~1.2 km boundary layer, so steep rays leave it quickly.
float hazeTransmission(float3 viewRay, float3 worldRay, float distance)
{
    if (ProjectionAndFog.w >= 0.0)
        return fogTransmission(viewRay * distance);
    float hazePath = min(distance, 1200.0 / max(worldRay.z, 0.04));
    return exp(-FogSunLobeSky.w * hazePath);
}

float3 fogRadiance(float3 viewRay)
{
    float3 color = CloudBrightnessBackground.yzw;
    float lobe = length(FogSunLobeSky.xyz);
    if (lobe > 1.0e-5)
    {
        float phase = phaseHG(dot(viewRay, FogSunLobeSky.xyz / lobe), 0.75);
        color *= 1.0 + float3(1.0, 0.86, 0.68) * (lobe * phase);
    }
    return color;
}

float cloudDensity(float3 p, bool detail)
{
    float thickness = AmbientColorThickness.w;
    float h = (p.z - CloudOriginHeightStyle.z) / thickness;
    if (h <= 0.0 || h >= 1.0)
        return 0.0;
    float2 xy = CloudOriginHeightStyle.xy + p.xy;
    float2 q = xy / 2400.0;
    q += (float2(valueNoise2(q * 0.5 + 17.3), valueNoise2(q * 0.5 + 41.9)) - 0.5) * 0.7;
    float base = saturate((fbm2(q, detail ? 4 : 3) - 0.22) / 0.56);
    float coverage = SunColorCoverage.w;
    float density;
    if (WindStratiform.z > 0.5)
    {
        float underside = saturate((h - 0.2 * (1.0 - base)) * 5.0) * saturate((1.0 - h) * 3.0);
        density = saturate((base - (1.0 - coverage)) / 0.25 + 0.35) * underside;
    }
    else
    {
        // Upper heights require stronger base noise, which rounds the cumulus tops.
        float threshold = 1.0 - coverage + 0.55 * h * h;
        density = saturate((base - threshold) / max(1.0 - threshold, 0.08)) * saturate(h * 12.0);
    }
    if (detail && density > 0.0)
    {
        float3 dp = float3(xy, h * thickness + CloudTimeExtinction.x * 0.6) / 380.0;
        float erosion = 0.625 * valueNoise3(dp) + 0.375 * valueNoise3(dp * 2.7 + 5.1);
        float k = (1.0 - erosion) * 0.42;
        density = saturate((density - k) / (1.0 - k));
    }
    return density;
}

// Ray-marches the cloud slab. Returns premultiplied radiance in rgb and transmission in a;
// hitDistance receives the transmission-weighted cloud distance.
float4 marchCloudLayer(float3 ray, float jitter, out float hitDistance)
{
    float base = CloudOriginHeightStyle.z;
    float top = base + AmbientColorThickness.w;
    float t0;
    float t1;
    hitDistance = 0.0;
    if (abs(ray.z) < 1.0e-4)
    {
        if (base > 0.0 || top < 0.0)
            return float4(0.0, 0.0, 0.0, 1.0);
        t0 = 0.0;
        t1 = 20000.0;
    }
    else
    {
        float ta = base / ray.z;
        float tb = top / ray.z;
        t0 = max(min(ta, tb), 0.0);
        t1 = max(ta, tb);
        if (t1 <= 0.0 || t0 > 90000.0)
            return float4(0.0, 0.0, 0.0, 1.0);
    }
    t1 = min(t1, t0 + AmbientColorThickness.w * 8.0);
    hitDistance = t0;

    int steps = (int)SunDirectionSteps.w;
    int lightSteps = (int)CloudTimeExtinction.w;
    float dt = (t1 - t0) / steps;
    float3 sun = SunDirectionSteps.xyz;
    float cosine = dot(ray, sun);
    float phase = lerp(phaseHG(cosine, 0.6), phaseHG(cosine, -0.25), 0.3);
    // Multiply scattered light loses most of its directionality.
    float softPhase = lerp(phaseHG(cosine, 0.3), phaseHG(cosine, -0.15), 0.3);
    float extinction = CloudTimeExtinction.y;
    bool sunLit = dot(SunColorCoverage.rgb, float3(1.0, 1.0, 1.0)) > 1.0e-4;

    float3 scattered = float3(0.0, 0.0, 0.0);
    float transmission = 1.0;
    float weightedDistance = 0.0;
    float weight = 0.0;
    for (int i = 0; i < steps; ++i)
    {
        float t = t0 + (i + jitter) * dt;
        float3 p = ray * t;
        float density = cloudDensity(p, true);
        if (density <= 0.003)
            continue;
        float3 light = float3(0.0, 0.0, 0.0);
        if (sunLit)
        {
            // Sample the sun path up to the layer top so thick decks shade their undersides.
            float toTop = clamp((top - p.z) / max(sun.z, 0.1), 50.0,
                                3.0 * AmbientColorThickness.w);
            float lightStep = toTop / max(lightSteps, 1);
            float opticalDepth = 0.0;
            for (int j = 0; j < lightSteps; ++j)
                opticalDepth += cloudDensity(p + sun * (lightStep * (j + 0.5)), false);
            opticalDepth *= extinction * lightStep;
            // Two-octave multiple-scattering approximation (Wrenninge 2013) keeps thick cores
            // from turning black without a forward-scattering glow through the whole deck.
            float direct = exp(-opticalDepth) * phase;
            float multiple = 0.5 * exp(-0.25 * opticalDepth) * softPhase;
            light = SunColorCoverage.rgb * (0.75 * (direct + multiple));
        }
        float h = saturate((p.z - base) / AmbientColorThickness.w);
        light += AmbientColorThickness.rgb * lerp(0.75, 1.15, h);
        float stepTransmission = exp(-density * extinction * dt);
        float absorbed = transmission * (1.0 - stepTransmission);
        scattered += light * absorbed;
        weightedDistance += t * absorbed;
        weight += absorbed;
        transmission *= stepTransmission;
        if (transmission < 0.01)
            break;
    }
    if (weight > 1.0e-4)
        hitDistance = weightedDistance / weight;
    return float4(scattered, transmission);
}

float4 flatCloudLayer(float3 ray, out float hitDistance)
{
    hitDistance = 0.0;
    float cloudHeight = CloudOriginHeightStyle.z;
    if (ray.z <= 0.01 || cloudHeight <= 0.0)
        return float4(0.0, 0.0, 0.0, 1.0);
    hitDistance = cloudHeight / ray.z;
    float2 p = (CloudOriginHeightStyle.xy + ray.xy * hitDistance) / 1800.0;
    float noise = 0.5333 * valueNoise2(p) + 0.2667 * valueNoise2(p * 2.0)
                + 0.1333 * valueNoise2(p * 4.0) + 0.0667 * valueNoise2(p * 8.0);
    int style = (int)CloudOriginHeightStyle.w;
    float threshold = style == 0 ? 0.62 : style == 1 ? 0.53 : style == 2 ? 0.43 : 0.24;
    float coverage = smoothstep(threshold, threshold + 0.12, noise) *
                     smoothstep(0.01, 0.12, ray.z);
    float3 color = lerp(AmbientColorThickness.rgb * 0.85,
                        AmbientColorThickness.rgb * 1.1 + SunColorCoverage.rgb * 0.35, noise);
    return float4(color * coverage, 1.0 - coverage);
}

float4 cirrusLayer(float3 ray)
{
    float amount = CloudTimeExtinction.z;
    if (amount <= 0.0 || ray.z <= 0.02)
        return float4(0.0, 0.0, 0.0, 1.0);
    float height = max(7500.0 - FogCameraAndWorldUpX.x,
                       CloudOriginHeightStyle.z + AmbientColorThickness.w + 1500.0);
    if (height <= 0.0)
        return float4(0.0, 0.0, 0.0, 1.0);
    float distance = height / ray.z;
    float2 xy = CloudOriginHeightStyle.xy * 1.8 + ray.xy * distance;
    float2 along = WindStratiform.xy;
    float2 q = float2(dot(xy, along), dot(xy, float2(-along.y, along.x))) / float2(9000.0, 1400.0);
    float noise = fbm2(q + (float2(valueNoise2(q * 0.7), 0.0) - 0.5), 3);
    float alpha = smoothstep(0.5, 0.82, noise) * amount * smoothstep(0.02, 0.15, ray.z) *
                  (1.0 - smoothstep(60000.0, 120000.0, distance));
    float3 color = SunColorCoverage.rgb * phaseHG(dot(ray, SunDirectionSteps.xyz), 0.6) * 0.55 +
                   AmbientColorThickness.rgb * 1.1;
    return float4(color * alpha, 1.0 - alpha);
}

float4 shadeSky(float4 pixelPosition, float2 positionNdc)
{
    float3 viewRay = normalize(float3(positionNdc / ProjectionAndFog.xy, -1.0));
    float3 worldRay = normalize(float3(
        dot(float3(ViewRow0.x, ViewRow1.x, ViewRow2.x), viewRay),
        dot(float3(ViewRow0.y, ViewRow1.y, ViewRow2.y), viewRay),
        dot(float3(ViewRow0.z, ViewRow1.z, ViewRow2.z), viewRay)));

    float3 clouds = float3(0.0, 0.0, 0.0);
    float cloudTransmission = 1.0;
    float cloudDistance = 0.0;
    if (WindStratiform.w > 0.5)
    {
        float4 layer;
        if (SunDirectionSteps.w > 0.5)
        {
            float jitter = frac(52.9829189 * frac(dot(pixelPosition.xy,
                                                      float2(0.06711056, 0.00583715))));
            layer = marchCloudLayer(worldRay, jitter, cloudDistance);
            float4 cirrus = cirrusLayer(worldRay);
            layer.rgb += layer.a * cirrus.rgb;
            layer.a *= cirrus.a;
        }
        else
        {
            layer = flatCloudLayer(worldRay, cloudDistance);
        }
        // Distant layers dissolve into the horizon haze rather than ending abruptly.
        float fade = 1.0 - smoothstep(45000.0, 90000.0, cloudDistance);
        clouds = layer.rgb * fade;
        cloudTransmission = lerp(1.0, layer.a, fade);
    }
    float3 fog = fogRadiance(viewRay);
    float cloudVeil = hazeTransmission(viewRay, worldRay, max(cloudDistance, 1.0));
    float skyVeil = hazeTransmission(viewRay, worldRay, 30000.0);
    float alpha = 1.0 - cloudTransmission * skyVeil;
    float3 premultiplied = clouds * cloudVeil +
                           fog * ((1.0 - cloudVeil) + cloudTransmission * (cloudVeil - skyVeil));
    float3 color = alpha > 1.0e-4 ? premultiplied / alpha : float3(0.0, 0.0, 0.0);
    return float4(color, saturate(alpha));
}
)";

constexpr char pixelMainFull[] = R"(
struct PixelOutput
{
    float4 Color : SV_TARGET0;
    float2 Motion : SV_TARGET1;
    float Validity : SV_TARGET2;
    float LinearDepth : SV_TARGET3;
};

PixelOutput main(float4 position : SV_POSITION, float2 positionNdc : TEXCOORD0)
{
    PixelOutput output;
    output.Color = shadeSky(position, positionNdc);
    output.Motion = float2(0.0, 0.0);
    output.Validity = 0.0;
    output.LinearDepth = 0.0;
    return output;
}
)";

constexpr char pixelMainWithoutLinearDepth[] = R"(
struct PixelOutput
{
    float4 Color : SV_TARGET0;
    float2 Motion : SV_TARGET1;
    float Validity : SV_TARGET2;
};

PixelOutput main(float4 position : SV_POSITION, float2 positionNdc : TEXCOORD0)
{
    PixelOutput output;
    output.Color = shadeSky(position, positionNdc);
    output.Motion = float2(0.0, 0.0);
    output.Validity = 0.0;
    return output;
}
)";

constexpr char pixelMainColorOnly[] = R"(
float4 main(float4 position : SV_POSITION, float2 positionNdc : TEXCOORD0) : SV_TARGET0
{
    return shadeSky(position, positionNdc);
}
)";

struct alignas(16) CloudParameters {
    std::array<float, 4> viewRow0;
    std::array<float, 4> viewRow1;
    std::array<float, 4> viewRow2;
    std::array<float, 4> projectionAndFog;
    std::array<float, 4> cloudOriginHeightStyle;
    std::array<float, 4> cloudBrightnessBackground;
    std::array<float, 4> fogCameraAndWorldUpX;
    std::array<float, 4> sunDirectionSteps;
    std::array<float, 4> sunColorCoverage;
    std::array<float, 4> ambientColorThickness;
    std::array<float, 4> cloudTimeExtinction;
    std::array<float, 4> fogSunLobeSky;
    std::array<float, 4> windStratiform;
};

static_assert(sizeof(CloudParameters) == sizeof(float) * 52);

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

} // namespace

struct DiligentWeatherClouds::Impl {
    Diligent::RefCntAutoPtr<Diligent::IRenderDevice> device;
    Diligent::RefCntAutoPtr<Diligent::IPipelineState> pipeline;
    Diligent::RefCntAutoPtr<Diligent::IShaderResourceBinding> bindings;
    Diligent::RefCntAutoPtr<Diligent::IBuffer> parameters;
    bool includeLinearDepth = true;
    bool colorOnly = false;

    Impl(Diligent::IRenderDevice& renderDevice, Diligent::TEXTURE_FORMAT colorFormat,
         DiligentMultisampling multisampling, bool withLinearDepth, bool withColorOnly)
        : device(&renderDevice), includeLinearDepth(withLinearDepth), colorOnly(withColorOnly) {
        using namespace Diligent;
        if (colorFormat == TEX_FORMAT_UNKNOWN) {
            throw std::invalid_argument("Diligent cloud color format must be specified");
        }
        diligent_detail::validateSamples(renderDevice, colorFormat, TEX_FORMAT_D32_FLOAT,
                                         multisampling.samples);
        auto vertexShader = diligent_detail::createShader(
            renderDevice, SHADER_TYPE_VERTEX, "OpenBus weather cloud VS", vertexShaderSource);
        const std::string pixelSource =
            std::string(pixelShaderCommon) + (colorOnly            ? pixelMainColorOnly
                                              : includeLinearDepth ? pixelMainFull
                                                                   : pixelMainWithoutLinearDepth);
        auto pixelShader = diligent_detail::createShader(
            renderDevice, SHADER_TYPE_PIXEL, "OpenBus weather cloud PS", pixelSource.c_str());

        GraphicsPipelineStateCreateInfo info;
        info.PSODesc.Name = "OpenBus procedural weather clouds";
        info.PSODesc.PipelineType = PIPELINE_TYPE_GRAPHICS;
        info.GraphicsPipeline.NumRenderTargets = colorOnly ? 1 : includeLinearDepth ? 4 : 3;
        info.GraphicsPipeline.RTVFormats[0] = colorFormat;
        if (!colorOnly) {
            info.GraphicsPipeline.RTVFormats[1] = TEX_FORMAT_RG32_FLOAT;
            info.GraphicsPipeline.RTVFormats[2] = TEX_FORMAT_R8_UNORM;
            if (includeLinearDepth) {
                info.GraphicsPipeline.RTVFormats[3] = TEX_FORMAT_R32_FLOAT;
            }
        }
        info.GraphicsPipeline.DSVFormat = TEX_FORMAT_D32_FLOAT;
        info.GraphicsPipeline.SmplDesc.Count = multisampling.samples;
        info.GraphicsPipeline.PrimitiveTopology = PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        info.GraphicsPipeline.RasterizerDesc.CullMode = CULL_MODE_NONE;
        info.GraphicsPipeline.DepthStencilDesc.DepthEnable = False;
        info.GraphicsPipeline.DepthStencilDesc.DepthWriteEnable = False;
        auto& colorBlend = info.GraphicsPipeline.BlendDesc.RenderTargets[0];
        colorBlend.BlendEnable = True;
        colorBlend.SrcBlend = BLEND_FACTOR_SRC_ALPHA;
        colorBlend.DestBlend = BLEND_FACTOR_INV_SRC_ALPHA;
        colorBlend.BlendOp = BLEND_OPERATION_ADD;
        colorBlend.SrcBlendAlpha = BLEND_FACTOR_ONE;
        colorBlend.DestBlendAlpha = BLEND_FACTOR_INV_SRC_ALPHA;
        colorBlend.BlendOpAlpha = BLEND_OPERATION_ADD;
        info.pVS = vertexShader;
        info.pPS = pixelShader;
        renderDevice.CreateGraphicsPipelineState(info, &pipeline);
        require(static_cast<bool>(pipeline), "Failed to create Diligent weather cloud pipeline");

        BufferDesc bufferInfo;
        bufferInfo.Name = "OpenBus weather cloud parameters";
        bufferInfo.Size = sizeof(CloudParameters);
        bufferInfo.Usage = USAGE_DYNAMIC;
        bufferInfo.BindFlags = BIND_UNIFORM_BUFFER;
        bufferInfo.CPUAccessFlags = CPU_ACCESS_WRITE;
        renderDevice.CreateBuffer(bufferInfo, nullptr, &parameters);
        require(static_cast<bool>(parameters), "Failed to create Diligent cloud parameter buffer");
        auto* variable = pipeline->GetStaticVariableByName(SHADER_TYPE_PIXEL, "CloudParameters");
        require(variable != nullptr, "Diligent cloud parameter binding is missing");
        variable->Set(parameters);
        pipeline->CreateShaderResourceBinding(&bindings, true);
        require(static_cast<bool>(bindings), "Failed to create Diligent cloud shader bindings");
    }
};

DiligentWeatherClouds::DiligentWeatherClouds(Diligent::IRenderDevice& device,
                                             Diligent::TEXTURE_FORMAT colorFormat,
                                             DiligentMultisampling multisampling,
                                             bool includeLinearDepth, bool colorOnly)
    : impl_(std::make_unique<Impl>(device, colorFormat, multisampling, includeLinearDepth,
                                   colorOnly)) {}

DiligentWeatherClouds::~DiligentWeatherClouds() = default;

bool DiligentWeatherClouds::draw(
    Diligent::IDeviceContext& context, const Matrix4& view, const Matrix4& projection,
    const DiligentWeatherFog& fog, const DiligentWeatherAtmosphere& atmosphere,
    const std::array<double, 3>& sunDirection, DiligentWeatherQuality quality,
    std::optional<WeatherCloudType> type, std::optional<double> baseAboveGroundMeters,
    std::optional<double> windDirectionDegrees, std::optional<double> windSpeedMetersPerSecond,
    std::optional<double> brightness, double groundHeightMeters, double simulationSeconds) {
    WeatherState weather;
    weather.cloudType = type;
    weather.cloudBaseAboveGroundMeters = baseAboveGroundMeters;
    weather.windDirectionDegrees = windDirectionDegrees;
    weather.windSpeedMetersPerSecond = windSpeedMetersPerSecond;
    weather.brightness = brightness;
    validateWeatherState(weather);

    const auto finiteMatrix = [](const Matrix4& matrix) {
        return std::all_of(matrix.begin(), matrix.end(),
                           [](double value) { return std::isfinite(value); });
    };
    const auto finiteFloats = [](const std::array<float, 3>& values) {
        return std::all_of(values.begin(), values.end(),
                           [](float value) { return std::isfinite(value); });
    };
    if (!finiteMatrix(view) || !finiteMatrix(projection) || !std::isfinite(groundHeightMeters) ||
        !std::isfinite(simulationSeconds)) {
        throw std::invalid_argument("Diligent cloud camera, ground, or time is invalid");
    }
    if (!std::isfinite(fog.density) || fog.density < 0.0F || !std::isfinite(fog.layerHeight) ||
        (fog.layerHeight < 0.0F && fog.layerHeight != -1.0F) || !std::isfinite(fog.cameraHeight) ||
        !finiteFloats(fog.worldUpView) || !finiteFloats(fog.color) ||
        !finiteFloats(fog.sunInscatterView)) {
        throw std::invalid_argument("Diligent cloud fog parameters are invalid");
    }
    if (!finiteFloats(atmosphere.sunColor) || !finiteFloats(atmosphere.ambientColor) ||
        !std::all_of(sunDirection.begin(), sunDirection.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Diligent cloud lighting is invalid");
    }
    if (!std::isfinite(projection[0]) || !std::isfinite(projection[5]) || projection[0] == 0.0 ||
        projection[5] == 0.0) {
        throw std::invalid_argument("Diligent cloud projection scale is invalid");
    }

    // Aerosol extinction above a clear (20 km visibility) reference veils the sky texture; a
    // bounded fog layer uses its own path through the layer instead.
    constexpr double clearAirExtinction = 3.912023005428146 / 20000.0;
    const float skyHazeExtinction =
        fog.layerHeight >= 0.0F ? 0.0F
                                : static_cast<float>(std::max(
                                      static_cast<double>(fog.density) - clearAirExtinction, 0.0));
    const bool fogVeil = fog.layerHeight >= 0.0F ? fog.density > 0.0F : skyHazeExtinction > 0.0F;
    if (!type && !fogVeil) {
        return false;
    }

    const std::array<double, 3> eye = {
        -(view[0] * view[12] + view[1] * view[13] + view[2] * view[14]),
        -(view[4] * view[12] + view[5] * view[13] + view[6] * view[14]),
        -(view[8] * view[12] + view[9] * view[13] + view[10] * view[14])};
    const double direction = windDirectionDegrees.value_or(0.0) * 3.14159265358979323846 / 180.0;
    const double distance = windDirectionDegrees && windSpeedMetersPerSecond
                                ? *windSpeedMetersPerSecond * simulationSeconds
                                : 0.0;
    constexpr double cloudPeriodMeters = 1800.0 * 1024.0;
    const double originX = eye[0] + std::sin(direction) * distance;
    const double originY = eye[1] + std::cos(direction) * distance;
    const double height = groundHeightMeters + baseAboveGroundMeters.value_or(1500.0) - eye[2];
    if (!std::isfinite(originX) || !std::isfinite(originY) || !std::isfinite(height)) {
        throw std::invalid_argument("Diligent cloud wind or height is invalid");
    }
    const double clampedHeight =
        std::clamp(height, -MAX_CLOUD_BASE_ABOVE_GROUND_METERS, MAX_CLOUD_BASE_ABOVE_GROUND_METERS);
    const double sunLength = std::hypot(sunDirection[0], sunDirection[1], sunDirection[2]);
    const std::array<double, 3> sun =
        sunLength > 1.0e-8
            ? std::array<double, 3>{sunDirection[0] / sunLength, sunDirection[1] / sunLength,
                                    sunDirection[2] / sunLength}
            : std::array<double, 3>{0.0, 0.0, 1.0};
    const WeatherCloudLayerShape shape =
        type ? weatherCloudLayerShape(*type) : WeatherCloudLayerShape{0.0, 1000.0, 0.0, 0.0, false};
    const float steps = quality == DiligentWeatherQuality::Low      ? 0.0F
                        : quality == DiligentWeatherQuality::Medium ? 12.0F
                                                                    : 24.0F;
    const float lightSteps = quality == DiligentWeatherQuality::High ? 2.0F : 1.0F;
    const float sceneBrightness = static_cast<float>(brightness.value_or(1.0));
    const auto viewRows = diligent_detail::matrixRows(view);
    const CloudParameters values{
        {viewRows[0], viewRows[1], viewRows[2], viewRows[3]},
        {viewRows[4], viewRows[5], viewRows[6], viewRows[7]},
        {viewRows[8], viewRows[9], viewRows[10], viewRows[11]},
        {static_cast<float>(projection[0]), static_cast<float>(projection[5]), fog.density,
         fog.layerHeight},
        {static_cast<float>(std::fmod(originX, cloudPeriodMeters)),
         static_cast<float>(std::fmod(originY, cloudPeriodMeters)),
         static_cast<float>(clampedHeight), type ? static_cast<float>(*type) : 0.0F},
        {sceneBrightness, fog.color[0], fog.color[1], fog.color[2]},
        {fog.cameraHeight, fog.worldUpView[0], fog.worldUpView[1], fog.worldUpView[2]},
        {static_cast<float>(sun[0]), static_cast<float>(sun[1]), static_cast<float>(sun[2]), steps},
        {atmosphere.sunColor[0], atmosphere.sunColor[1], atmosphere.sunColor[2],
         static_cast<float>(shape.coverage)},
        {atmosphere.ambientColor[0], atmosphere.ambientColor[1], atmosphere.ambientColor[2],
         static_cast<float>(shape.thicknessMeters)},
        {static_cast<float>(std::fmod(simulationSeconds, 100000.0)),
         static_cast<float>(shape.extinctionPerMeter), static_cast<float>(shape.cirrusAmount),
         lightSteps},
        {fog.sunInscatterView[0], fog.sunInscatterView[1], fog.sunInscatterView[2],
         skyHazeExtinction},
        {static_cast<float>(std::sin(direction)), static_cast<float>(std::cos(direction)),
         shape.stratiform ? 1.0F : 0.0F, type ? 1.0F : 0.0F}};

    void* mapped = nullptr;
    context.MapBuffer(impl_->parameters, Diligent::MAP_WRITE, Diligent::MAP_FLAG_DISCARD, mapped);
    require(mapped != nullptr, "Failed to map Diligent weather cloud parameters");
    std::memcpy(mapped, &values, sizeof(values));
    context.UnmapBuffer(impl_->parameters, Diligent::MAP_WRITE);

    context.SetPipelineState(impl_->pipeline);
    context.CommitShaderResources(impl_->bindings,
                                  Diligent::RESOURCE_STATE_TRANSITION_MODE_TRANSITION);
    Diligent::DrawAttribs attributes;
    attributes.NumVertices = 3;
    context.Draw(attributes);
    return true;
}

} // namespace openbus::rendering
