#include "config/OmsiSkyConfigurationLoader.h"

#include "config/ConfigurationParser.h"
#include "core/Utf8Path.h"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

namespace openbus::config {
namespace {

std::vector<std::string> readValues(Reader& reader, const std::filesystem::path& path,
                                    const std::string& tag, std::size_t count) {
    std::vector<std::string> values;
    values.reserve(count);
    for (std::size_t index = 0; index < count; ++index) {
        Line line;
        if (!reader.next(line) || line.isKeyword()) {
            throw std::runtime_error(pathToUtf8(path) + ": incomplete [" + tag + "] values");
        }
        values.push_back(line.text);
    }
    return values;
}

void validateTexturePath(const std::string& value, const std::filesystem::path& sourcePath) {
    std::string normalized = value;
    std::replace(normalized.begin(), normalized.end(), '\\', '/');
    const std::filesystem::path texturePath(normalized);
    if (texturePath.empty() || texturePath.is_absolute() || texturePath.has_root_name() ||
        std::any_of(texturePath.begin(), texturePath.end(),
                    [](const std::filesystem::path& component) { return component == ".."; })) {
        throw std::runtime_error(pathToUtf8(sourcePath) +
                                 ": sky texture path must stay relative to the OMSI texture root: " +
                                 value);
    }
}

} // namespace

OmsiSkyConfiguration loadOmsiSkyConfiguration(const std::filesystem::path& path) {
    Reader reader(path);
    if (!reader.isOpen()) {
        throw std::runtime_error("Cannot open OMSI sky configuration " + pathToUtf8(path));
    }

    OmsiSkyConfiguration result;
    bool foundSkyTextures = false;
    bool foundTwilightBounds = false;
    Line line;
    while (reader.next(line)) {
        if (!line.isKeyword()) {
            continue;
        }

        const std::string tag = lower(line.keyword());
        if (tag == "sky_textures") {
            if (foundSkyTextures) {
                throw std::runtime_error(pathToUtf8(path) +
                                         ": duplicate [sky_textures] section");
            }
            foundSkyTextures = true;
            const std::vector<std::string> values =
                readValues(reader, path, tag, result.texturePaths.size());
            for (std::size_t index = 0; index < result.texturePaths.size(); ++index) {
                validateTexturePath(values[index], path);
                result.texturePaths[index] = values[index];
            }
        } else if (tag == "twilight_start_end") {
            if (foundTwilightBounds) {
                throw std::runtime_error(pathToUtf8(path) +
                                         ": duplicate [twilight_start_end] section");
            }
            foundTwilightBounds = true;
            const std::vector<std::string> values = readValues(reader, path, tag, 2);
            if (!parseDouble(values[0], result.twilightStartDegrees) ||
                !parseDouble(values[1], result.twilightEndDegrees) ||
                result.twilightStartDegrees < -90.0 || result.twilightStartDegrees >= 0.0 ||
                result.twilightEndDegrees <= 0.0 || result.twilightEndDegrees > 90.0) {
                throw std::runtime_error(pathToUtf8(path) +
                                         ": [twilight_start_end] must contain one negative and "
                                         "one positive elevation in [-90, 90]");
            }
        }
    }

    if (!foundSkyTextures || !foundTwilightBounds) {
        throw std::runtime_error(pathToUtf8(path) +
                                 ": expected [sky_textures] and [twilight_start_end]");
    }
    return result;
}

} // namespace openbus::config
