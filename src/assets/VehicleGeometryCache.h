#pragma once

#include "assets/VehicleMeshGeometry.h"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace openbus::rendering {

// The key is a complete snapshot of the inputs consumed by
// prepareVehicleMeshGeometry, not a fingerprint of a source filename.
struct VehicleGeometrySnapshot {
    std::vector<std::byte> key;
    std::size_t vertexCount = 0;
};

std::optional<VehicleGeometrySnapshot>
snapshotVehicleGeometry(const ParsedObj& model, std::span<const ObjTriangle* const> triangles,
                        std::string& diagnostic);

std::optional<std::vector<std::byte>> encodeVehicleGeometry(std::span<const ModelVertex> vertices,
                                                            std::size_t expectedCount,
                                                            std::string& diagnostic);

std::optional<std::vector<ModelVertex>> decodeVehicleGeometry(std::span<const std::byte> bytes,
                                                              std::size_t expectedCount,
                                                              std::string& diagnostic);

} // namespace openbus::rendering
