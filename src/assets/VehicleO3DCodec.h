#pragma once

#include "assets/ObjLoader.h"

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace openbus::rendering {

// Encodes one parsed mesh, including animation bones and material identity.
// Unsupported or invalid values are rejected so callers can use source parsing.
std::optional<std::vector<std::byte>> encodeVehicleO3D(const ParsedObj& mesh,
                                                       std::string& diagnostic);
std::optional<ParsedObj> decodeVehicleO3D(std::span<const std::byte> bytes,
                                          std::string& diagnostic);

} // namespace openbus::rendering
