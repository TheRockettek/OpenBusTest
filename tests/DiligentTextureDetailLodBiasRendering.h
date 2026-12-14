#pragma once

namespace Diligent {
struct IDeviceContext;
struct IRenderDevice;
} // namespace Diligent

void verifyDiligentTextureDetailLodBiasRendering(Diligent::IRenderDevice& device,
                                                 Diligent::IDeviceContext& context);
