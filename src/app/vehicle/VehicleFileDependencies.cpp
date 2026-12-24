#include "app/vehicle/VehicleFileDependencies.h"

#include "config/VehicleMeshLookupProbe.h"
#include "core/AssetPath.h"
#include "core/RegularFileReader.h"

#include <algorithm>
#include <array>
#include <system_error>

#ifdef OPENBUS_VEHICLE_DEPENDENCIES_PROBE_HOOKS
void vehicleDependenciesProbePoint(const char* stage);
#endif

namespace openbus::app::vehicle {
namespace {

constexpr std::size_t chunkSize = 64U * 1024;

enum class CandidateState { Missing, Regular, Unsupported };

CandidateState candidateState(const std::filesystem::path& requested,
                              std::filesystem::path& resolved, std::string& diagnostic) {
    // strictAccess avoids both stale path results and stale directory indexes.
    // It can still scan an arbitrarily large directory; it is not a work bound.
    resolved = openbus::assets::resolveCaseInsensitivePath(requested, true).lexically_normal();
    std::error_code error;
    const auto status = std::filesystem::status(resolved, error);
    if (error == std::errc::no_such_file_or_directory ||
        (!error && status.type() == std::filesystem::file_type::not_found)) {
        return CandidateState::Missing;
    }
    if (error || !std::filesystem::is_regular_file(status)) {
        diagnostic = "candidate is inaccessible or not a regular file";
        return CandidateState::Unsupported;
    }
    return CandidateState::Regular;
}

bool readSelected(const std::filesystem::path& path, std::vector<std::uint8_t>& bytes,
                  std::string& diagnostic) {
#ifdef OPENBUS_VEHICLE_DEPENDENCIES_PROBE_HOOKS
    vehicleDependenciesProbePoint("before-open");
#endif
    openbus::RegularFileReader input(path);
    if (!input.valid()) {
        diagnostic = "cannot open selected regular source with verified reader";
        return false;
    }
    std::array<char, chunkSize> buffer{};
    for (;;) {
        std::size_t count = 0;
        if (!input.read(buffer.data(), buffer.size(), count)) {
            diagnostic = "selected source read failed";
            return false;
        }
        if (count > VehicleFileDependencies::maxSourceBytes - bytes.size()) {
            diagnostic = "selected source exceeds snapshot limit";
            return false;
        }
        bytes.insert(bytes.end(), buffer.data(), buffer.data() + count);
        if (count == 0) {
            return true;
        }
    }
}

bool sameBytes(const std::filesystem::path& path, std::span<const std::uint8_t> bytes) {
#ifdef OPENBUS_VEHICLE_DEPENDENCIES_PROBE_HOOKS
    vehicleDependenciesProbePoint("before-open");
#endif
    openbus::RegularFileReader input(path);
    if (!input.valid()) {
        return false;
    }
    std::array<char, chunkSize> buffer{};
    std::size_t offset = 0;
    for (;;) {
        std::size_t count = 0;
        if (!input.read(buffer.data(), buffer.size(), count) || count > bytes.size() - offset ||
            !std::equal(buffer.begin(), buffer.begin() + count, bytes.begin() + offset,
                        [](char left, std::uint8_t right) {
                            return static_cast<unsigned char>(left) == right;
                        })) {
            return false;
        }
        if (count == 0) {
            return offset == bytes.size();
        }
        offset += count;
    }
}

bool validAbsolutePath(const std::filesystem::path& path) {
    return path.is_absolute() && path.native().find(std::filesystem::path::value_type{}) ==
                                     std::filesystem::path::string_type::npos;
}

} // namespace

std::optional<VehicleFileDependencies>
VehicleFileDependencies::captureObserved(const VehicleMeshLookupTrace& trace,
                                         std::string& diagnostic) {
    diagnostic.clear();
    if (!trace.complete || trace.observations.empty() ||
        trace.observations.size() > maxCandidates) {
        diagnostic = "incomplete or oversized lookup";
        return std::nullopt;
    }
    const auto& lastObservation = trace.observations.back();
    const bool selectedBundle =
        lastObservation.kind == VehicleMeshLookupKind::BundleExists && lastObservation.matched;
    if (selectedBundle != !trace.bundleEntry.empty() ||
        trace.bundleEntry.find('\0') != std::string::npos) {
        diagnostic = "bundle entry does not match the observed selection";
        return std::nullopt;
    }
    try {
        std::size_t pathUnits = trace.selectedPath.native().size();
        if (pathUnits > maxPathUnits || trace.bundleEntry.size() > maxPathUnits - pathUnits) {
            diagnostic = "observed paths exceed snapshot limit";
            return std::nullopt;
        }
        pathUnits += trace.bundleEntry.size();
        std::vector<std::filesystem::path> candidates;
        candidates.reserve(trace.observations.size());
        for (std::size_t index = 0; index < trace.observations.size(); ++index) {
            const auto& observation = trace.observations[index];
            if (!validAbsolutePath(observation.requested) ||
                !validAbsolutePath(observation.resolved) ||
                observation.requested.native().size() > maxPathUnits - pathUnits) {
                diagnostic = "invalid or oversized observed path";
                return std::nullopt;
            }
            pathUnits += observation.requested.native().size();
            if (observation.resolved.native().size() > maxPathUnits - pathUnits) {
                diagnostic = "observed paths exceed snapshot limit";
                return std::nullopt;
            }
            pathUnits += observation.resolved.native().size();
            if (observation.kind != VehicleMeshLookupKind::BundleExists &&
                observation.kind != VehicleMeshLookupKind::RegularFile) {
                diagnostic = "unsupported lookup predicate";
                return std::nullopt;
            }
            const bool last = index + 1 == trace.observations.size();
            if (observation.matched != (last && !trace.selectedPath.empty()) ||
                (observation.matched && observation.resolved.lexically_normal() !=
                                            trace.selectedPath.lexically_normal())) {
                diagnostic = "observations do not describe the selected mesh";
                return std::nullopt;
            }
            std::filesystem::path resolved;
            const auto state = candidateState(observation.requested, resolved, diagnostic);
            if (state == CandidateState::Unsupported) {
                return std::nullopt;
            }
            if (resolved != observation.resolved.lexically_normal() ||
                (state == CandidateState::Regular) != observation.matched) {
                diagnostic = "fresh lookup differs from loader observation";
                return std::nullopt;
            }
            candidates.push_back(observation.requested);
        }
        auto result = capture(candidates, trace.selectedPath, diagnostic);
        if (result) {
            result->selectedBundleEntry_ = trace.bundleEntry;
        }
        return result;
    } catch (const std::filesystem::filesystem_error& error) {
        diagnostic = std::string("dependency lookup failed: ") + error.what();
        return std::nullopt;
    }
}

std::optional<VehicleFileDependencies>
VehicleFileDependencies::capture(std::span<const std::filesystem::path> candidates,
                                 const std::filesystem::path& expectedSelected,
                                 std::string& diagnostic) {
    diagnostic.clear();
    if (candidates.empty() || candidates.size() > maxCandidates ||
        (!expectedSelected.empty() && !validAbsolutePath(expectedSelected))) {
        diagnostic = "invalid candidate count or selected path";
        return std::nullopt;
    }
    try {
        VehicleFileDependencies result;
        std::size_t pathUnits = expectedSelected.native().size();
        if (pathUnits > maxPathUnits) {
            diagnostic = "candidate paths exceed snapshot limit";
            return std::nullopt;
        }
        for (const auto& candidate : candidates) {
            if (!validAbsolutePath(candidate) ||
                candidate.native().size() > maxPathUnits - pathUnits) {
                diagnostic = "invalid or oversized candidate path";
                return std::nullopt;
            }
            pathUnits += candidate.native().size();
            result.candidates_.push_back(candidate.lexically_normal());
            std::filesystem::path resolved;
            const auto state = candidateState(result.candidates_.back(), resolved, diagnostic);
            if (state == CandidateState::Unsupported) {
                return std::nullopt;
            }
            if (state == CandidateState::Regular) {
                if (resolved.native().size() > maxPathUnits) {
                    diagnostic = "resolved path exceeds snapshot limit";
                    return std::nullopt;
                }
                if (resolved != expectedSelected.lexically_normal()) {
                    diagnostic = "fresh lookup differs from loader selection";
                    return std::nullopt;
                }
                result.selectedPath_ = std::move(resolved);
                if (!readSelected(result.selectedPath_, result.selectedBytes_, diagnostic)) {
                    return std::nullopt;
                }
                break;
            }
        }
        if (result.selectedPath_.empty() && !expectedSelected.empty()) {
            diagnostic = "fresh lookup differs from loader selection";
            return std::nullopt;
        }
#ifdef OPENBUS_VEHICLE_DEPENDENCIES_PROBE_HOOKS
        vehicleDependenciesProbePoint("before-capture-recheck");
#endif
        if (!result.matches(diagnostic)) {
            return std::nullopt;
        }
        return result;
    } catch (const std::filesystem::filesystem_error& error) {
        diagnostic = std::string("dependency lookup failed: ") + error.what();
        return std::nullopt;
    }
}

bool VehicleFileDependencies::matches(std::string& diagnostic) const {
    diagnostic.clear();
    if (candidates_.empty()) {
        diagnostic = "empty dependency witness";
        return false;
    }
    try {
        for (std::size_t index = 0; index < candidates_.size(); ++index) {
            std::filesystem::path resolved;
            const auto state = candidateState(candidates_[index], resolved, diagnostic);
            if (state == CandidateState::Unsupported) {
                return false;
            }
            const bool selected = !selectedPath_.empty() && index + 1 == candidates_.size();
            if (selected) {
                if (state != CandidateState::Regular || resolved != selectedPath_ ||
                    !sameBytes(resolved, selectedBytes_)) {
                    diagnostic = "selected source or resolution changed";
                    return false;
                }
            } else if (state != CandidateState::Missing) {
                diagnostic = "previously missing candidate appeared";
                return false;
            }
        }
        return true;
    } catch (const std::filesystem::filesystem_error& error) {
        diagnostic = std::string("dependency lookup failed: ") + error.what();
        return false;
    }
}

} // namespace openbus::app::vehicle
