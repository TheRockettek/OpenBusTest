#pragma once

// Only the isolated vehicle dependency probe compiles the loader with these
// hooks. They do not form a complete dependency inventory.
#include <filesystem>
#include <string>
#include <vector>

namespace openbus::app::vehicle {

enum class VehicleMeshLookupKind { RegularFile, BundleExists };

struct VehicleMeshLookupObservation {
    VehicleMeshLookupKind kind;
    std::filesystem::path requested;
    std::filesystem::path resolved;
    bool matched;
};

struct VehicleMeshLookupTrace {
    std::vector<VehicleMeshLookupObservation> observations;
    std::filesystem::path selectedPath;
    std::string bundleEntry;
    bool complete = false;
};

// Implemented by the probe executable, not by normal builds.
void vehicleMeshLookupBegin();
void vehicleMeshLookupObserved(VehicleMeshLookupKind kind, const std::filesystem::path& requested,
                               const std::filesystem::path& resolved, bool matched);
void vehicleMeshLookupEnd(const std::filesystem::path& selectedPath,
                          const std::string& bundleEntry);

} // namespace openbus::app::vehicle
