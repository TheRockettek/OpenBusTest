#include "app/runtime/RenderLoopInternal.h"

#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
#include "app/human/DiligentHumanBridge.h"
#include "app/render/DiligentFrameRenderer.h"
#include "core/Utf8Path.h"
#include "render/map/MapRenderer.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>
#endif

void RenderLoop::prepareDiligentHumanAssets() {
#if defined(OPENBUS_DILIGENT_RENDERER_AVAILABLE)
    auto* diligentRenderer =
        dynamic_cast<openbus::rendering::DiligentFrameRenderer*>(framePresenter_.get());
    if (diligentRenderer == nullptr) {
        return;
    }
    if (mapRenderer_ == nullptr) {
        static_cast<void>(diligentRenderer->retainHumanAssets({}));
        return;
    }
    std::vector<std::string> liveHumanModelKeys;
    std::unordered_set<std::string> uniqueHumanModelKeys;
    const std::size_t maximumModelCount = scheduledPassengerHumanModels_.size() +
                                          humanTrafficActors_.size() +
                                          trafficFleet_.vehicles.size();
    liveHumanModelKeys.reserve(maximumModelCount);
    uniqueHumanModelKeys.reserve(maximumModelCount);
    const auto prepareHumanModel = [&](const std::filesystem::path& path) {
        const std::string key = openbus::pathToUtf8(path.lexically_normal());
        if (key.empty() || !uniqueHumanModelKeys.insert(key).second) {
            return;
        }
        liveHumanModelKeys.push_back(key);
        auto source = diligentHumanRenderSources_.find(key);
        if (source == diligentHumanRenderSources_.end()) {
            std::optional<openbus::rendering::HumanTrafficRenderSource> loadedSource =
                mapRenderer_->humanTrafficRenderSource(path);
            if (!loadedSource.has_value()) {
                return;
            }
            double radiusSquared = 0.0;
            for (const auto& [materialIndex, vertices] :
                 loadedSource->geometry.verticesByMaterial) {
                static_cast<void>(materialIndex);
                for (const auto& vertex : vertices) {
                    const double x = vertex.x;
                    const double y = vertex.y;
                    const double z = vertex.z;
                    radiusSquared = (std::max)(radiusSquared, x * x + y * y + z * z);
                }
            }
            diligentHumanBoundingRadii_.insert_or_assign(key, std::sqrt(radiusSquared));
            source =
                diligentHumanRenderSources_
                    .emplace(key,
                             std::make_shared<const openbus::rendering::HumanTrafficRenderSource>(
                                 std::move(*loadedSource)))
                    .first;
        }
        static_cast<void>(
            openbus::rendering::prepareDiligentHumanAsset(*diligentRenderer, key, *source->second));
    };
    for (const std::filesystem::path& path : scheduledPassengerHumanModels_) {
        prepareHumanModel(path);
    }
    for (const HumanTrafficState& human : humanTrafficActors_) {
        prepareHumanModel(std::filesystem::path(human.actor.modelPath));
    }
    for (const TrafficVehicleState& trafficVehicle : trafficFleet_.vehicles) {
        if (trafficVehicle.vehicle != nullptr && trafficVehicle.populationEnabled &&
            trafficVehicle.vehicle->mapTrafficTileActive && trafficVehicle.actor.driverModelPath) {
            prepareHumanModel(std::filesystem::path(*trafficVehicle.actor.driverModelPath));
        }
    }
    static_cast<void>(diligentRenderer->retainHumanAssets(liveHumanModelKeys));
#endif
}
