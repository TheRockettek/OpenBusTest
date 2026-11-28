// Script textures, bitmap fonts, text textures and the texture Lua API.

#include "scripting/ScriptRuntimeImpl.h"

namespace {

struct FontFileStamp {
    std::filesystem::file_time_type modified;
    std::uintmax_t size = 0;
};

struct FontDirectoryIndex {
    std::filesystem::file_time_type modified;
    std::unordered_map<std::string, FontFileStamp> fileStampsByPath;
    std::unordered_map<std::string, std::filesystem::path> pathsByName;
};

std::mutex& fontDirectoryIndexMutex() {
    static std::mutex mutex;
    return mutex;
}

std::unordered_map<std::string, std::shared_ptr<const FontDirectoryIndex>>& fontDirectoryIndexes() {
    static std::unordered_map<std::string, std::shared_ptr<const FontDirectoryIndex>> indexes;
    return indexes;
}

std::string normalizedFontDirectoryKey(const std::filesystem::path& directory) {
    std::error_code error;
    std::filesystem::path normalized = std::filesystem::absolute(directory, error);
    if (error) {
        normalized = directory;
    }
    normalized = normalized.lexically_normal();
    std::string key = normalized.generic_string();
#ifdef _WIN32
    std::transform(key.begin(), key.end(), key.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
#endif
    return key;
}

std::string normalizedFontFileKey(const std::filesystem::path& path) {
    std::string key = path.lexically_normal().generic_string();
#ifdef _WIN32
    std::transform(key.begin(), key.end(), key.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
#endif
    return key;
}

bool readFontFileStamp(const std::filesystem::path& path, FontFileStamp& stamp,
                       std::error_code& error) {
    stamp.modified = std::filesystem::last_write_time(path, error);
    if (error) {
        return false;
    }
    stamp.size = std::filesystem::file_size(path, error);
    return !error;
}

bool sameFontFileStamp(const FontFileStamp& left, const FontFileStamp& right) {
    return left.modified == right.modified && left.size == right.size;
}

bool fontDirectoryFilesUnchanged(
    const std::filesystem::path& directory,
    const std::unordered_map<std::string, FontFileStamp>& indexedStamps) {
    std::unordered_map<std::string, FontFileStamp> currentStamps;
    std::error_code error;
    std::filesystem::directory_iterator entry(directory, error);
    const std::filesystem::directory_iterator end;
    for (; !error && entry != end; entry.increment(error)) {
        std::error_code statusError;
        if (!entry->is_regular_file(statusError) || statusError ||
            lower(entry->path().extension().string()) != ".oft") {
            if (statusError) {
                return false;
            }
            continue;
        }
        FontFileStamp stamp;
        if (!readFontFileStamp(entry->path(), stamp, statusError)) {
            return false;
        }
        currentStamps.emplace(normalizedFontFileKey(entry->path()), stamp);
    }
    if (error || currentStamps.size() != indexedStamps.size()) {
        return false;
    }
    for (const auto& [path, stamp] : indexedStamps) {
        const auto current = currentStamps.find(path);
        if (current == currentStamps.end() || !sameFontFileStamp(stamp, current->second)) {
            return false;
        }
    }
    return true;
}

std::vector<std::string> readFontLines(const std::filesystem::path& path, bool& succeeded) {
    std::vector<std::string> lines;
    std::ifstream input(path);
    if (!input) {
        scriptRuntimeLogger.Warning("Could not open font definition '" + path.string() + "'");
        succeeded = false;
        return lines;
    }
    std::string line;
    while (std::getline(input, line)) {
        const std::size_t first = line.find_first_not_of(" \t\r\n");
        if (first == std::string::npos) {
            lines.emplace_back();
        } else {
            const std::size_t last = line.find_last_not_of(" \t\r\n");
            lines.push_back(line.substr(first, last - first + 1));
        }
    }
    succeeded = !input.bad();
    if (!succeeded) {
        scriptRuntimeLogger.Warning("Could not read font definition '" + path.string() + "'");
    }
    return lines;
}

std::shared_ptr<const FontDirectoryIndex> fontDirectoryIndex(const std::filesystem::path& directory,
                                                             const std::string& requestedName) {
    const std::string key = normalizedFontDirectoryKey(directory);
    std::lock_guard<std::mutex> lock(fontDirectoryIndexMutex());
    auto& indexes = fontDirectoryIndexes();
    std::error_code error;
    const auto status = std::filesystem::status(directory, error);
    if (error || !std::filesystem::is_directory(status)) {
        indexes.erase(key);
        if (error && error != std::errc::no_such_file_or_directory &&
            error != std::errc::not_a_directory) {
            scriptRuntimeLogger.Warning("Could not inspect font directory '" + directory.string() +
                                        "': " + error.message());
        }
        return std::make_shared<FontDirectoryIndex>();
    }
    const auto modified = std::filesystem::last_write_time(directory, error);
    if (error) {
        indexes.erase(key);
        scriptRuntimeLogger.Warning("Could not read font directory timestamp '" +
                                    directory.string() + "': " + error.message());
        return std::make_shared<FontDirectoryIndex>();
    }
    const auto cached = indexes.find(key);
    if (cached != indexes.end() && cached->second->modified == modified) {
        const auto found = cached->second->pathsByName.find(requestedName);
        if (found != cached->second->pathsByName.end()) {
            const auto indexedStamp =
                cached->second->fileStampsByPath.find(normalizedFontFileKey(found->second));
            FontFileStamp currentStamp;
            if (indexedStamp != cached->second->fileStampsByPath.end() &&
                readFontFileStamp(found->second, currentStamp, error) &&
                sameFontFileStamp(indexedStamp->second, currentStamp)) {
                return cached->second;
            }
        } else if (fontDirectoryFilesUnchanged(directory, cached->second->fileStampsByPath)) {
            return cached->second;
        }
    }

    auto index = std::make_shared<FontDirectoryIndex>();
    index->modified = modified;
    bool complete = true;
    std::filesystem::directory_iterator entry(directory, error);
    const std::filesystem::directory_iterator end;
    for (; !error && entry != end; entry.increment(error)) {
        std::error_code statusError;
        if (!entry->is_regular_file(statusError) || statusError ||
            lower(entry->path().extension().string()) != ".oft") {
            if (statusError) {
                complete = false;
                scriptRuntimeLogger.Warning("Could not inspect font file '" +
                                            entry->path().string() + "': " + statusError.message());
            }
            continue;
        }
        FontFileStamp stamp;
        if (!readFontFileStamp(entry->path(), stamp, statusError)) {
            complete = false;
            scriptRuntimeLogger.Warning("Could not read font file metadata '" +
                                        entry->path().string() + "': " + statusError.message());
            continue;
        }
        index->fileStampsByPath.emplace(normalizedFontFileKey(entry->path()), stamp);
        bool readSucceeded = false;
        const std::vector<std::string> lines = readFontLines(entry->path(), readSucceeded);
        complete = complete && readSucceeded;
        for (std::size_t lineIndex = 0; lineIndex + 5 < lines.size(); ++lineIndex) {
            std::string section = lines[lineIndex];
            std::transform(
                section.begin(), section.end(), section.begin(),
                [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
            if (section != "[newfont]") {
                continue;
            }
            std::string name = lines[lineIndex + 1];
            std::transform(name.begin(), name.end(), name.begin(), [](unsigned char character) {
                return static_cast<char>(std::tolower(character));
            });
            index->pathsByName.try_emplace(std::move(name), entry->path());
        }
    }
    if (error) {
        indexes.erase(key);
        scriptRuntimeLogger.Warning("Could not list font directory '" + directory.string() +
                                    "': " + error.message());
        return index;
    }
    if (complete) {
        indexes.insert_or_assign(key, index);
    } else {
        indexes.erase(key);
    }
    return index;
}

std::filesystem::path findFontPath(const std::filesystem::path& sourcePath,
                                   const std::string& name) {
    std::filesystem::path sourceDirectory = sourcePath.parent_path();
    while (!sourceDirectory.empty()) {
        const std::shared_ptr<const FontDirectoryIndex> index =
            fontDirectoryIndex(sourceDirectory / "Fonts", name);
        const auto found = index->pathsByName.find(name);
        if (found != index->pathsByName.end()) {
            return found->second;
        }
        const std::filesystem::path parentDirectory = sourceDirectory.parent_path();
        if (parentDirectory == sourceDirectory) {
            break;
        }
        sourceDirectory = parentDirectory;
    }
    return {};
}

bool captureFontSearchDirectories(
    const std::filesystem::path& sourcePath,
    std::vector<ScriptFontSearchDirectoryStamp>& directories) {
    directories.clear();
    std::filesystem::path sourceDirectory = sourcePath.parent_path();
    while (!sourceDirectory.empty()) {
        const std::filesystem::path fontDirectory = sourceDirectory / "Fonts";
        std::error_code error;
        const std::filesystem::file_time_type modified =
            std::filesystem::last_write_time(fontDirectory, error);
        const bool exists = !error;
        if (error && error != std::errc::no_such_file_or_directory &&
            error != std::errc::not_a_directory) {
            return false;
        }
        directories.push_back({fontDirectory, modified, exists});
        const std::filesystem::path parentDirectory = sourceDirectory.parent_path();
        if (parentDirectory == sourceDirectory) {
            break;
        }
        sourceDirectory = parentDirectory;
    }
    return true;
}

bool fontSearchDirectoriesUnchanged(
    const std::filesystem::path& sourcePath,
    const std::vector<ScriptFontSearchDirectoryStamp>& cachedDirectories) {
    std::vector<ScriptFontSearchDirectoryStamp> currentDirectories;
    if (!captureFontSearchDirectories(sourcePath, currentDirectories) ||
        currentDirectories.size() != cachedDirectories.size()) {
        return false;
    }
    for (std::size_t index = 0; index < cachedDirectories.size(); ++index) {
        const auto& cached = cachedDirectories[index];
        const auto& current = currentDirectories[index];
        if (cached.path != current.path || cached.exists != current.exists ||
            (cached.exists && cached.modified != current.modified)) {
            return false;
        }
    }
    return true;
}

bool decodeUtf8Codepoint(const std::string& value, std::size_t offset, std::uint32_t& codepoint,
                         std::size_t& sequenceLength) {
    if (offset >= value.size()) {
        return false;
    }
    const auto firstByte = static_cast<unsigned char>(value[offset]);
    sequenceLength = 0;
    codepoint = 0;
    if (firstByte >= 0xc2U && firstByte <= 0xdfU) {
        sequenceLength = 2;
        codepoint = firstByte & 0x1fU;
    } else if (firstByte >= 0xe0U && firstByte <= 0xefU) {
        sequenceLength = 3;
        codepoint = firstByte & 0x0fU;
    } else if (firstByte >= 0xf0U && firstByte <= 0xf4U) {
        sequenceLength = 4;
        codepoint = firstByte & 0x07U;
    }

    bool validSequence = sequenceLength != 0 && offset + sequenceLength <= value.size();
    for (std::size_t index = 1; validSequence && index < sequenceLength; ++index) {
        const auto nextByte = static_cast<unsigned char>(value[offset + index]);
        validSequence = (nextByte & 0xc0U) == 0x80U;
        codepoint = (codepoint << 6U) | (nextByte & 0x3fU);
    }
    if (validSequence) {
        const auto secondByte = static_cast<unsigned char>(value[offset + 1]);
        validSequence = (sequenceLength != 3 || (firstByte != 0xe0U || secondByte >= 0xa0U)) &&
                        (sequenceLength != 3 || (firstByte != 0xedU || secondByte < 0xa0U)) &&
                        (sequenceLength != 4 || (firstByte != 0xf0U || secondByte >= 0x90U)) &&
                        (sequenceLength != 4 || (firstByte != 0xf4U || secondByte <= 0x8fU));
    }
    return validSequence;
}

} // namespace

void script_detail::prepareFontSearch(const std::filesystem::path& sourcePath,
                                      const std::vector<std::string>& fontNames) {
    openbus::rendering::TraceScope trace("script", "ScriptRuntime.prepareFontSearch");
    for (const std::string& fontName : fontNames) {
        if (fontName.empty()) {
            continue;
        }
        const std::string normalizedName = lower(fontName);
        {
            openbus::rendering::TraceScope lookupTrace("script",
                                                       "ScriptRuntime.prepareFontSearch.lookup");
            static_cast<void>(findFontPath(sourcePath, normalizedName));
        }
    }
}

bool ScriptRuntime::Impl::floatToInt(float value, int& result) {
    const double numericValue = static_cast<double>(value);
    if (!std::isfinite(numericValue) ||
        numericValue < static_cast<double>(std::numeric_limits<int>::min()) ||
        numericValue > static_cast<double>(std::numeric_limits<int>::max())) {
        return false;
    }
    result = static_cast<int>(value);
    return true;
}

bool ScriptRuntime::Impl::validDrawingOrigin(int value) {
    return value >= -openbus::scripting::maxScriptTextureDimension &&
           value <= openbus::scripting::maxScriptTextureDimension;
}

std::uint8_t ScriptRuntime::Impl::colorChannel(float value) {
    if (!std::isfinite(value)) {
        return 0;
    }
    return static_cast<std::uint8_t>(std::clamp(value, 0.0F, 255.0F));
}

std::uint32_t ScriptRuntime::Impl::packedColor(float value) {
    if (!std::isfinite(value) || value <= 0.0F) {
        return 0;
    }
    return static_cast<std::uint32_t>(
        std::min(static_cast<double>(value),
                 static_cast<double>(std::numeric_limits<std::uint32_t>::max())));
}

bool ScriptRuntime::Impl::validTextureIndex(int index) {
    return openbus::scripting::validScriptTextureIndex(index);
}

std::size_t ScriptRuntime::Impl::currentTextureBytes() const {
    std::size_t bytes = 0;
    for (const auto& [index, texture] : scriptTextures) {
        (void)index;
        bytes += texture.pixels.size();
    }
    for (const auto& [index, texture] : textTextures) {
        (void)index;
        bytes += texture.pixels.size();
    }
    return bytes;
}

bool ScriptRuntime::Impl::canReplaceTextureBytes(std::size_t oldBytes, std::size_t newBytes) const {
    const std::size_t currentBytes = currentTextureBytes();
    return oldBytes <= currentBytes &&
           newBytes <= openbus::scripting::maxScriptTextureBytesPerSurface &&
           newBytes <= openbus::scripting::maxScriptTextureBytesPerRuntime &&
           currentBytes - oldBytes <=
               openbus::scripting::maxScriptTextureBytesPerRuntime - newBytes;
}

ScriptRuntime::Impl::ScriptTexture ScriptRuntime::Impl::configuredScriptTexture(int index) {
    ScriptTexture texture;
    texture.revision = ++revisionCounter;
    if (!validTextureIndex(index)) {
        return texture;
    }
    const auto found = scriptTextureDimensions.find(index);
    if (found == scriptTextureDimensions.end()) {
        return texture;
    }
    texture.width = found->second.first;
    texture.height = found->second.second;
    const std::size_t byteSize =
        openbus::scripting::scriptTextureByteSize(texture.width, texture.height);
    const auto existing = scriptTextures.find(index);
    const std::size_t oldBytes =
        existing == scriptTextures.end() ? 0U : existing->second.pixels.size();
    if (byteSize == 0 || !canReplaceTextureBytes(oldBytes, byteSize)) {
        texture.width = 1;
        texture.height = 1;
        texture.pixels.assign(4, 0);
        return texture;
    }
    texture.pixels.assign(byteSize, 0);
    return texture;
}

std::array<std::uint8_t, 7> ScriptRuntime::Impl::glyph(int character) {
    switch (character) {
    case 'A':
        return {14, 17, 17, 31, 17, 17, 17};
    case 'B':
        return {30, 17, 17, 30, 17, 17, 30};
    case 'C':
        return {14, 17, 16, 16, 16, 17, 14};
    case 'D':
        return {30, 17, 17, 17, 17, 17, 30};
    case 'E':
        return {31, 16, 16, 30, 16, 16, 31};
    case 'F':
        return {31, 16, 16, 30, 16, 16, 16};
    case 'G':
        return {14, 17, 16, 23, 17, 17, 14};
    case 'H':
        return {17, 17, 17, 31, 17, 17, 17};
    case 'I':
        return {14, 4, 4, 4, 4, 4, 14};
    case 'J':
        return {7, 2, 2, 2, 2, 18, 12};
    case 'K':
        return {17, 18, 20, 24, 20, 18, 17};
    case 'L':
        return {16, 16, 16, 16, 16, 16, 31};
    case 'M':
        return {17, 27, 21, 21, 17, 17, 17};
    case 'N':
        return {17, 25, 25, 21, 19, 19, 17};
    case 'O':
        return {14, 17, 17, 17, 17, 17, 14};
    case 'P':
        return {30, 17, 17, 30, 16, 16, 16};
    case 'Q':
        return {14, 17, 17, 17, 21, 18, 13};
    case 'R':
        return {30, 17, 17, 30, 20, 18, 17};
    case 'S':
        return {15, 16, 16, 14, 1, 1, 30};
    case 'T':
        return {31, 4, 4, 4, 4, 4, 4};
    case 'U':
        return {17, 17, 17, 17, 17, 17, 14};
    case 'V':
        return {17, 17, 17, 17, 17, 10, 4};
    case 'W':
        return {17, 17, 17, 21, 21, 27, 17};
    case 'X':
        return {17, 17, 10, 4, 10, 17, 17};
    case 'Y':
        return {17, 17, 10, 4, 4, 4, 4};
    case 'Z':
        return {31, 1, 2, 4, 8, 16, 31};
    case 'a':
        return {0, 0, 14, 1, 15, 17, 15};
    case 'b':
        return {16, 16, 30, 17, 17, 17, 30};
    case 'c':
        return {0, 0, 14, 16, 16, 17, 14};
    case 'd':
        return {1, 1, 15, 17, 17, 17, 15};
    case 'e':
        return {0, 0, 14, 17, 31, 16, 14};
    case 'f':
        return {6, 9, 8, 28, 8, 8, 8};
    case 'g':
        return {0, 15, 17, 17, 15, 1, 14};
    case 'h':
        return {16, 16, 30, 17, 17, 17, 17};
    case 'i':
        return {4, 0, 12, 4, 4, 4, 14};
    case 'j':
        return {2, 0, 6, 2, 2, 18, 12};
    case 'k':
        return {16, 16, 18, 20, 24, 20, 18};
    case 'l':
        return {12, 4, 4, 4, 4, 4, 14};
    case 'm':
        return {0, 0, 26, 21, 21, 21, 21};
    case 'n':
        return {0, 0, 30, 17, 17, 17, 17};
    case 'o':
        return {0, 0, 14, 17, 17, 17, 14};
    case 'p':
        return {0, 30, 17, 17, 30, 16, 16};
    case 'q':
        return {0, 15, 17, 17, 15, 1, 1};
    case 'r':
        return {0, 0, 22, 25, 16, 16, 16};
    case 's':
        return {0, 0, 15, 16, 14, 1, 30};
    case 't':
        return {8, 8, 28, 8, 8, 9, 6};
    case 'u':
        return {0, 0, 17, 17, 17, 19, 13};
    case 'v':
        return {0, 0, 17, 17, 17, 10, 4};
    case 'w':
        return {0, 0, 17, 17, 21, 21, 10};
    case 'x':
        return {0, 0, 17, 10, 4, 10, 17};
    case 'y':
        return {0, 0, 17, 17, 15, 1, 14};
    case 'z':
        return {0, 0, 31, 2, 4, 8, 31};
    case '0':
        return {14, 17, 19, 21, 25, 17, 14};
    case '1':
        return {4, 12, 4, 4, 4, 4, 14};
    case '2':
        return {14, 17, 1, 2, 4, 8, 31};
    case '3':
        return {30, 1, 1, 14, 1, 1, 30};
    case '4':
        return {2, 6, 10, 18, 31, 2, 2};
    case '5':
        return {31, 16, 16, 30, 1, 1, 30};
    case '6':
        return {14, 16, 16, 30, 17, 17, 14};
    case '7':
        return {31, 1, 2, 4, 8, 8, 8};
    case '8':
        return {14, 17, 17, 14, 17, 17, 14};
    case '9':
        return {14, 17, 17, 15, 1, 1, 14};
    case '!':
        return {4, 4, 4, 4, 4, 0, 4};
    case '"':
        return {10, 10, 10, 0, 0, 0, 0};
    case '#':
        return {10, 31, 10, 10, 31, 10, 0};
    case '$':
        return {4, 15, 20, 14, 5, 30, 4};
    case '%':
        return {24, 25, 2, 4, 8, 19, 3};
    case '&':
        return {12, 18, 20, 8, 21, 18, 13};
    case '\'':
        return {4, 4, 2, 0, 0, 0, 0};
    case '(':
        return {2, 4, 8, 8, 8, 4, 2};
    case ')':
        return {8, 4, 2, 2, 2, 4, 8};
    case '*':
        return {0, 4, 21, 14, 21, 4, 0};
    case ',':
        return {0, 0, 0, 0, 4, 4, 8};
    case ';':
        return {0, 4, 0, 0, 4, 4, 8};
    case '<':
        return {2, 4, 8, 16, 8, 4, 2};
    case '=':
        return {0, 31, 0, 31, 0, 0, 0};
    case '>':
        return {8, 4, 2, 1, 2, 4, 8};
    case '-':
        return {0, 0, 0, 31, 0, 0, 0};
    case '_':
        return {0, 0, 0, 0, 0, 0, 31};
    case '[':
        return {14, 8, 8, 8, 8, 8, 14};
    case '\\':
        return {16, 8, 8, 4, 2, 2, 1};
    case ']':
        return {14, 2, 2, 2, 2, 2, 14};
    case '^':
        return {4, 10, 17, 0, 0, 0, 0};
    case '`':
        return {8, 4, 2, 0, 0, 0, 0};
    case '{':
        return {2, 4, 4, 8, 4, 4, 2};
    case '|':
        return {4, 4, 4, 4, 4, 4, 4};
    case '}':
        return {8, 4, 4, 2, 4, 4, 8};
    case '~':
        return {0, 0, 9, 22, 0, 0, 0};
    case 0xa0:
    case 0x2000:
    case 0x2001:
    case 0x2002:
    case 0x2003:
    case 0x2004:
    case 0x2005:
    case 0x2006:
    case 0x2007:
    case 0x2008:
    case 0x2009:
    case 0x200a:
    case 0x202f:
    case 0x205f:
    case 0x3000:
        return {0, 0, 0, 0, 0, 0, 0};
    case 0xa1:
        return {4, 0, 4, 4, 4, 4, 4};
    case 0xa2:
        return {4, 14, 17, 16, 17, 14, 4};
    case 0xa3:
        return {6, 8, 8, 30, 8, 8, 31};
    case 0xa5:
        return {17, 10, 31, 4, 31, 4, 4};
    case 0xa7:
        return {14, 16, 14, 17, 14, 1, 14};
    case 0xb7:
        return {0, 0, 4, 4, 0, 0, 0};
    case 0xb6:
        return {30, 21, 21, 30, 20, 20, 20};
    case 0xab:
        return {0, 5, 10, 20, 10, 5, 0};
    case 0xa9:
        return {14, 17, 23, 20, 23, 17, 14};
    case 0xae:
        return {14, 17, 30, 20, 30, 17, 14};
    case 0xb1:
        return {0, 4, 4, 31, 4, 31, 0};
    case 0xd7:
        return {0, 17, 10, 4, 10, 17, 0};
    case 0xf7:
        return {0, 4, 0, 31, 0, 4, 0};
    case 0xbb:
        return {0, 20, 10, 5, 10, 20, 0};
    case 0xbf:
        return {4, 0, 4, 2, 4, 17, 14};
    case 0xc1:
        return {4, 8, 14, 17, 31, 17, 17};
    case 0xc3:
        return {10, 5, 14, 17, 17, 31, 17};
    case 0xc7:
        return {14, 17, 16, 16, 16, 18, 12};
    case 0xc9:
        return {4, 8, 31, 16, 30, 16, 31};
    case 0xcd:
        return {2, 4, 14, 4, 4, 4, 14};
    case 0xd0:
        return {30, 17, 17, 31, 17, 17, 30};
    case 0xd1:
        return {10, 5, 17, 25, 21, 19, 17};
    case 0xd3:
        return {4, 8, 14, 17, 17, 17, 14};
    case 0xd5:
        return {10, 5, 14, 17, 17, 17, 14};
    case 0xda:
        return {4, 8, 17, 17, 17, 17, 14};
    case 0xc4:
        return {10, 14, 17, 17, 31, 17, 17};
    case 0xc6:
        return {15, 20, 20, 31, 20, 20, 23};
    case 0xd6:
        return {10, 14, 17, 17, 17, 17, 14};
    case 0xd8:
        return {14, 17, 19, 21, 25, 17, 14};
    case 0xdc:
        return {10, 17, 17, 17, 17, 17, 14};
    case 0xdf:
        return {12, 18, 16, 28, 18, 18, 28};
    case 0xde:
        return {30, 17, 17, 30, 16, 16, 16};
    case 0xe1:
        return {4, 8, 14, 1, 15, 17, 15};
    case 0xe3:
        return {10, 5, 14, 1, 15, 17, 15};
    case 0xe7:
        return {0, 0, 14, 16, 16, 17, 12};
    case 0xe9:
        return {4, 8, 14, 17, 31, 16, 14};
    case 0xed:
        return {2, 4, 12, 4, 4, 4, 14};
    case 0xf0:
        return {1, 15, 17, 31, 17, 17, 15};
    case 0xf1:
        return {10, 5, 30, 17, 17, 17, 17};
    case 0xf3:
        return {4, 8, 14, 17, 17, 17, 14};
    case 0xf5:
        return {10, 5, 14, 17, 17, 17, 14};
    case 0xfa:
        return {4, 8, 17, 17, 17, 19, 13};
    case 0xe4:
        return {10, 0, 14, 1, 15, 17, 15};
    case 0xe6:
        return {0, 13, 18, 31, 20, 20, 15};
    case 0xf6:
        return {10, 0, 14, 17, 17, 17, 14};
    case 0xfe:
        return {16, 30, 17, 30, 16, 16, 16};
    case 0xf8:
        return {0, 14, 19, 21, 25, 14, 0};
    case 0xfc:
        return {10, 0, 17, 17, 17, 19, 13};
    case 0x20ac:
        return {14, 17, 24, 16, 24, 17, 14};
    case 0x2122:
        return {0, 0, 21, 31, 10, 0, 0};
    case 0x2190:
        return {0, 4, 8, 31, 8, 4, 0};
    case 0x2191:
        return {4, 14, 21, 4, 4, 4, 4};
    case 0x2192:
        return {0, 4, 2, 31, 2, 4, 0};
    case 0x2193:
        return {4, 4, 4, 4, 21, 14, 4};
    case 0x2022:
        return {0, 0, 4, 14, 4, 0, 0};
    case 0x03b1:
        return {0, 14, 17, 15, 17, 15, 0};
    case 0x03b2:
        return {24, 20, 20, 30, 17, 17, 30};
    case 0xb5:
    case 0x03bc:
        return {0, 0, 17, 17, 17, 19, 29};
    case 0x03c0:
        return {31, 10, 10, 10, 10, 10, 10};
    case 0x03a9:
        return {14, 17, 17, 17, 10, 27, 0};
    case 0x2013:
        return {0, 0, 0, 14, 0, 0, 0};
    case 0x2014:
        return {0, 0, 0, 31, 0, 0, 0};
    case 0x2018:
        return {8, 4, 2, 0, 0, 0, 0};
    case 0x2019:
        return {2, 4, 8, 0, 0, 0, 0};
    case 0x201c:
        return {10, 10, 5, 0, 0, 0, 0};
    case 0x201d:
        return {0, 0, 0, 0, 5, 10, 10};
    case 0x2026:
        return {0, 0, 0, 0, 0, 21, 0};
    case '.':
        return {0, 0, 0, 0, 0, 0, 4};
    case ':':
        return {0, 4, 0, 0, 0, 4, 0};
    case '/':
        return {1, 2, 2, 4, 8, 8, 16};
    case '+':
        return {0, 4, 4, 31, 4, 4, 0};
    case '?':
        return {14, 17, 1, 2, 4, 0, 4};
    case 0xb0:
        return {4, 10, 4, 0, 0, 0, 0};
    case ' ':
        return {0, 0, 0, 0, 0, 0, 0};
    default:
        return {14, 17, 1, 2, 4, 0, 4};
    }
}

std::shared_ptr<ScriptRuntime::Impl::FontAsset>
ScriptRuntime::Impl::loadFont(const std::string& requestedName) {
    const std::string traceName = "ScriptRuntime::loadFont: " + requestedName;
    openbus::rendering::TraceScope trace("script", traceName.c_str());
    const std::string name = lower(requestedName);
    const auto cached = fonts.find(name);
    if (cached != fonts.end()) {
        if (cached->second != nullptr) {
            return cached->second;
        }
        const auto missingSearch = missingFontSearchDirectories.find(name);
        if (missingSearch != missingFontSearchDirectories.end()) {
            const auto timeSinceValidation =
                std::chrono::steady_clock::now() - missingSearch->second.lastValidated;
            if (timeSinceValidation < std::chrono::seconds(1) &&
                fontSearchDirectoriesUnchanged(configuration.sourcePath,
                                               missingSearch->second.directories)) {
                return nullptr;
            }
        }
        fonts.erase(cached);
        missingFontSearchDirectories.erase(name);
    }
    struct ProcessFontCache {
        std::mutex mutex;
        std::unordered_map<std::string, std::shared_ptr<FontAsset>> byRequest;
        std::unordered_map<std::string, std::shared_ptr<FontAsset>> byFile;
    };
    static ProcessFontCache processFonts;
    const auto cacheKey = [&name](const std::filesystem::path& path) {
        std::string key = normalizedFontDirectoryKey(path);
        key.push_back('\0');
        key += name;
        return key;
    };
    const std::string requestKey = cacheKey(configuration.sourcePath.parent_path());
    std::lock_guard<std::mutex> cacheLock(processFonts.mutex);
    const auto sharedRequest = processFonts.byRequest.find(requestKey);
    if (sharedRequest != processFonts.byRequest.end()) {
        fonts.emplace(name, sharedRequest->second);
        return sharedRequest->second;
    }
    const auto trimFontLine = [](const std::string& value) {
        const std::size_t first = value.find_first_not_of(" \t\r\n");
        if (first == std::string::npos) {
            return std::string();
        }
        const std::size_t last = value.find_last_not_of(" \t\r\n");
        return value.substr(first, last - first + 1);
    };
    const auto parseInteger = [&trimFontLine](const std::string& value, int& result) {
        try {
            const std::string normalized = trimFontLine(value);
            std::size_t consumed = 0;
            const int parsed = std::stoi(normalized, &consumed);
            if (consumed != normalized.size()) {
                return false;
            }
            result = parsed;
            return true;
        } catch (const std::exception&) {
            return false;
        }
    };
    std::filesystem::path fontPath;
    {
        openbus::rendering::TraceScope searchTrace("script", "ScriptRuntime.loadFont.search");
        fontPath = findFontPath(configuration.sourcePath, name);
    }
    if (fontPath.empty()) {
        fonts.emplace(name, nullptr);
        std::vector<ScriptFontSearchDirectoryStamp> searchDirectories;
        if (captureFontSearchDirectories(configuration.sourcePath, searchDirectories)) {
            missingFontSearchDirectories.insert_or_assign(
                name, ScriptMissingFontSearchCache{std::move(searchDirectories),
                                                   std::chrono::steady_clock::now()});
        }
        return nullptr;
    }
    const std::string fileKey = cacheKey(fontPath);
    const auto sharedFile = processFonts.byFile.find(fileKey);
    if (sharedFile != processFonts.byFile.end()) {
        processFonts.byRequest.emplace(requestKey, sharedFile->second);
        fonts.emplace(name, sharedFile->second);
        return sharedFile->second;
    }

    auto font = std::make_shared<FontAsset>();
    std::vector<std::string> lines;
    bool readSucceeded = false;
    {
        openbus::rendering::TraceScope readTrace("script", "ScriptRuntime.loadFont.readDefinition");
        lines = ::readFontLines(fontPath, readSucceeded);
    }
    if (!readSucceeded) {
        return nullptr;
    }
    bool fontImagesLoaded = false;
    for (std::size_t lineIndex = 0; lineIndex < lines.size(); ++lineIndex) {
        if (lines[lineIndex] != "[newfont]" && lines[lineIndex] != "[char]") {
            if (lines[lineIndex].size() > 2 && lines[lineIndex].front() == '[' &&
                lines[lineIndex].back() == ']') {
                openbus::config::logUnhandledConfigurationTag(
                    "font (.oft)", fontPath, lineIndex + 1,
                    lines[lineIndex].substr(1, lines[lineIndex].size() - 2),
                    "font section is not implemented");
            }
            continue;
        }
        const std::size_t valueCount = lines[lineIndex] == "[newfont]" ? 5 : 4;
        if (lineIndex + valueCount >= lines.size()) {
            continue;
        }
        const bool isNewFont = lines[lineIndex] == "[newfont]";
        std::vector<std::string> values(lines.begin() + lineIndex + 1,
                                        lines.begin() + lineIndex + valueCount + 1);
        lineIndex += valueCount;
        if (isNewFont) {
            fontImagesLoaded = false;
            int height = 0;
            int horizontalGap = 0;
            if (!parseInteger(values[3], height) || !parseInteger(values[4], horizontalGap) ||
                height <= 0) {
                continue;
            }
            font->height = height;
            font->horizontalGap = horizontalGap;
            const auto colorImagePath = fontPath.parent_path() / trimFontLine(values[1]);
            const auto alphaImagePath = fontPath.parent_path() / trimFontLine(values[2]);
            FontFileStamp colorStamp;
            FontFileStamp alphaStamp;
            std::error_code imageStampError;
            if (!readFontFileStamp(colorImagePath, colorStamp, imageStampError)) {
                scriptRuntimeLogger.Warning("Could not read font color image metadata '" +
                                            colorImagePath.string() +
                                            "': " + imageStampError.message());
                continue;
            }
            if (!readFontFileStamp(alphaImagePath, alphaStamp, imageStampError)) {
                scriptRuntimeLogger.Warning("Could not read font alpha image metadata '" +
                                            alphaImagePath.string() +
                                            "': " + imageStampError.message());
                continue;
            }
            bool colorLoaded = false;
            bool alphaLoaded = false;
            {
                openbus::rendering::TraceScope colorTrace("script",
                                                          "ScriptRuntime.loadFont.colorImage");
                colorLoaded =
                    openbus::rendering::TextureLoader::readImage(colorImagePath, font->colorImage);
            }
            {
                openbus::rendering::TraceScope alphaTrace("script",
                                                          "ScriptRuntime.loadFont.alphaImage");
                alphaLoaded =
                    openbus::rendering::TextureLoader::readImage(alphaImagePath, font->alphaImage);
            }
            if (!colorLoaded || !alphaLoaded) {
                scriptRuntimeLogger.Warning("Could not decode font images for '" +
                                            fontPath.string() + "'");
                continue;
            }
            fontImagesLoaded = true;
        } else {
            int left = 0;
            int right = 0;
            int top = 0;
            if (!parseInteger(values[1], left) || !parseInteger(values[2], right) ||
                !parseInteger(values[3], top) || right <= left || left < 0 || top < 0) {
                continue;
            }
            // Whitespace trimming leaves the literal space glyph empty.
            int code = values[0].empty() ? ' ' : static_cast<unsigned char>(values[0][0]);
            int numericCode = 0;
            // OFT [char] stores a literal character: "0" is the digit,
            // not codepoint zero. Keep multi-digit numeric extensions only.
            if (values[0].size() > 1 && parseInteger(values[0], numericCode) && numericCode >= 0 &&
                numericCode <= 255) {
                code = numericCode;
            } else if (values[0].size() > 1) {
                const auto firstByte = static_cast<unsigned char>(values[0][0]);
                const auto secondByte = static_cast<unsigned char>(values[0][1]);
                if ((firstByte == 0xc2U || firstByte == 0xc3U) && (secondByte & 0xc0U) == 0x80U) {
                    code = ((firstByte & 0x1fU) << 6U) | (secondByte & 0x3fU);
                }
            }
            font->glyphs[static_cast<std::size_t>(code)] = {left, right, top, true};
        }
    }
    if (!fontImagesLoaded || font->height <= 0 || font->colorImage.width <= 0 ||
        font->alphaImage.width <= 0) {
        fonts.emplace(name, nullptr);
        return nullptr;
    }
    processFonts.byFile.emplace(fileKey, font);
    processFonts.byRequest.emplace(requestKey, font);
    fonts.emplace(name, font);
    return font;
}

ScriptRuntime::Impl::ScriptTexture& ScriptRuntime::Impl::scriptTexture(Impl* runtime, int index) {
    return runtime->scriptTextures[index];
}

bool ScriptRuntime::Impl::popSystemInt(Impl* runtime, int& value) {
    return floatToInt(popSystemFloat(runtime), value);
}

bool ScriptRuntime::Impl::popSystemTextureIndex(Impl* runtime, int& index) {
    return popSystemInt(runtime, index) && validTextureIndex(index);
}

std::size_t ScriptRuntime::Impl::pixelOffset(const ScriptTexture& texture, int x, int y) {
    return (static_cast<std::size_t>(y) * texture.width + x) * 4;
}

void ScriptRuntime::Impl::setPixel(ScriptTexture& texture, int x, int y) {
    if (x < 0 || y < 0 || x >= texture.width || y >= texture.height) {
        return;
    }
    const std::size_t offset = pixelOffset(texture, x, y);
    texture.pixels[offset] = texture.color[1];
    texture.pixels[offset + 1] = texture.color[2];
    texture.pixels[offset + 2] = texture.color[3];
    texture.pixels[offset + 3] = texture.color[0];
    texture.revision = ++revisionCounter;
}

void ScriptRuntime::Impl::fillRect(ScriptTexture& texture, int x1, int y1, int x2, int y2) {
    const int left = std::max(0, std::min(x1, x2));
    const int top = std::max(0, std::min(y1, y2));
    const int right = std::min(texture.width - 1, std::max(x1, x2));
    const int bottom = std::min(texture.height - 1, std::max(y1, y2));
    if (left > right || top > bottom) {
        return;
    }
    const int width = right - left + 1;
    const int height = bottom - top + 1;
    const std::size_t pixelCount =
        static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    if (pixelCount > openbus::scripting::maxScriptTexturePixels) {
        return;
    }
    for (int y = top; y <= bottom; ++y) {
        for (int x = left; x <= right; ++x) {
            const std::size_t offset = pixelOffset(texture, x, y);
            texture.pixels[offset] = texture.color[1];
            texture.pixels[offset + 1] = texture.color[2];
            texture.pixels[offset + 2] = texture.color[3];
            texture.pixels[offset + 3] = texture.color[0];
        }
    }
    texture.revision = ++revisionCounter;
}

void ScriptRuntime::Impl::clearTexture(ScriptTexture& texture) {
    texture.pixels.assign(
        static_cast<std::size_t>(texture.width) * static_cast<std::size_t>(texture.height) * 4, 0);
}

void ScriptRuntime::Impl::drawText(ScriptTexture& texture, const std::string& value, int x, int y,
                                   std::array<std::uint8_t, 4> color, int letterSpacing,
                                   int maximumScale, TextAlignment alignment,
                                   bool centerVertically) {
    openbus::rendering::TraceScope trace("script", "ScriptRuntime.drawText");
    if (value.empty() || value.size() > openbus::scripting::maxScriptTextLength ||
        !openbus::scripting::validScriptTextureSize(texture.width, texture.height)) {
        return;
    }
    std::vector<int> characters;
    characters.reserve(value.size());
    for (std::size_t offset = 0; offset < value.size(); ++offset) {
        const auto firstByte = static_cast<unsigned char>(value[offset]);
        if (firstByte < 0x80U) {
            characters.push_back(firstByte);
            continue;
        }
        std::size_t sequenceLength = 0;
        std::uint32_t codepoint = 0;
        if (decodeUtf8Codepoint(value, offset, codepoint, sequenceLength)) {
            characters.push_back(static_cast<int>(codepoint));
            offset += sequenceLength - 1;
        } else {
            characters.push_back('?');
        }
    }

    std::size_t lineCount = 1;
    std::size_t longestLine = 0;
    std::size_t currentLineLength = 0;
    std::vector<std::size_t> lineLengths(1, 0);
    for (const int character : characters) {
        if (character == '@' || character == '\n') {
            longestLine = std::max(longestLine, currentLineLength);
            currentLineLength = 0;
            ++lineCount;
            lineLengths.emplace_back(0);
        } else if (character != '\r') {
            ++currentLineLength;
            ++lineLengths.back();
        }
    }
    longestLine = std::max(longestLine, currentLineLength);
    const int verticalScale =
        std::max(1, (texture.height - 2) / static_cast<int>(lineCount * 8 - 1));
    const int spacing = std::max(0, letterSpacing);
    const int availableWidth = std::max(
        1, texture.width - 2 - spacing * static_cast<int>(longestLine > 0 ? longestLine - 1 : 0));
    const int widthScale =
        std::max(1, availableWidth / std::max(1, 6 * static_cast<int>(longestLine)));
    const int scale = std::max(1, std::min({maximumScale, verticalScale, widthScale}));
    const int advance = 6 * scale + letterSpacing;
    const int lineScale = scale;
    const int textBlockHeight =
        static_cast<int>((lineCount - 1) * 8 * lineScale + 6 * lineScale + scale);
    const int verticalOffset =
        centerVertically ? std::max(0, (texture.height - textBlockHeight) / 2) : 0;
    int line = 0;
    int columnIndex = 0;
    for (const int character : characters) {
        if (character == '@' || character == '\n') {
            ++line;
            columnIndex = 0;
            continue;
        }
        if (character == '\r') {
            continue;
        }
        const auto rows = glyph(character);
        const std::size_t lineLength = lineLengths[static_cast<std::size_t>(line)];
        const int lineWidth =
            lineLength == 0 ? 0 : static_cast<int>((lineLength - 1) * advance + 5 * scale);
        const int remainingWidth = std::max(0, texture.width - lineWidth);
        const int horizontalOffset =
            alignment == TextAlignment::CenterRightBias ? (remainingWidth + 1) / 2
            : alignment == TextAlignment::Center || alignment == TextAlignment::CenterLeftBias
                ? remainingWidth / 2
            : alignment == TextAlignment::Right ? remainingWidth
                                                : 0;
        const int originX = x + horizontalOffset + columnIndex * advance;
        const int originY = y + verticalOffset + line * 8 * lineScale;
        for (int row = 0; row < 7; ++row) {
            for (int column = 0; column < 5; ++column) {
                if ((rows[static_cast<std::size_t>(row)] & (1 << (4 - column))) == 0) {
                    continue;
                }
                for (int offsetY = 0; offsetY < scale; ++offsetY) {
                    for (int offsetX = 0; offsetX < scale; ++offsetX) {
                        const int pixelX = originX + column * scale + offsetX;
                        const int pixelY = originY + row * lineScale + offsetY;
                        if (pixelX < 0 || pixelY < 0 || pixelX >= texture.width ||
                            pixelY >= texture.height) {
                            continue;
                        }
                        const std::size_t offset = pixelOffset(texture, pixelX, pixelY);
                        std::copy(color.begin(), color.end(), texture.pixels.begin() + offset);
                    }
                }
            }
        }
        ++columnIndex;
    }
    texture.revision = ++revisionCounter;
}

int ScriptRuntime::Impl::fontFallbackGlyphCode(const FontAsset& font) const {
    if (font.glyphs[static_cast<std::size_t>('?')].defined) {
        return '?';
    }
    for (std::size_t index = 0; index < font.glyphs.size(); ++index) {
        if (font.glyphs[index].defined) {
            return static_cast<int>(index);
        }
    }
    return -1;
}

int ScriptRuntime::Impl::decodeFontTextCode(const FontAsset& font, const std::string& value,
                                            std::size_t& characterIndex) const {
    const unsigned char character = static_cast<unsigned char>(value[characterIndex]);
    if (character == 0xef && characterIndex + 3 < value.size() &&
        static_cast<unsigned char>(value[characterIndex + 1]) == 0xbf &&
        static_cast<unsigned char>(value[characterIndex + 2]) == 0xbd &&
        value[characterIndex + 3] == 'c') {
        if (font.glyphs[176].defined) {
            characterIndex += 2;
            return 176;
        }
        return character;
    }
    std::uint32_t codepoint = 0;
    std::size_t sequenceLength = 0;
    if (decodeUtf8Codepoint(value, characterIndex, codepoint, sequenceLength)) {
        characterIndex += sequenceLength - 1;
        return static_cast<int>(codepoint);
    }
    return character;
}

int ScriptRuntime::Impl::resolveFontGlyphCode(const FontAsset& font, int code,
                                              int fallbackCode) const {
    if (code >= 0 && static_cast<std::size_t>(code) < font.glyphs.size() &&
        font.glyphs[static_cast<std::size_t>(code)].defined) {
        return code;
    }
    if (code >= 'a' && code <= 'z') {
        const int uppercaseCode = code - 'a' + 'A';
        if (font.glyphs[static_cast<std::size_t>(uppercaseCode)].defined) {
            return uppercaseCode;
        }
    }
    return fallbackCode;
}

bool ScriptRuntime::Impl::drawBitmapFontText(ScriptTexture& texture, const std::string& value,
                                             int x, int y, const TextTextureDefinition& definition,
                                             const FontAsset& font, bool centerVertically,
                                             int letterSpacing) {
    openbus::rendering::TraceScope trace("script", "ScriptRuntime.drawBitmapFontText");
    if (value.size() > openbus::scripting::maxScriptTextLength ||
        !openbus::scripting::validScriptTextureSize(texture.width, texture.height)) {
        return false;
    }
    const int fallbackCode = fontFallbackGlyphCode(font);
    if (fallbackCode < 0 || font.colorImage.width <= 0 || font.alphaImage.width <= 0) {
        return false;
    }
    std::vector<std::vector<const FontGlyph*>> lines(1);
    for (std::size_t characterIndex = 0; characterIndex < value.size(); ++characterIndex) {
        const unsigned char character = static_cast<unsigned char>(value[characterIndex]);
        if (character == '@' || character == '\n') {
            lines.emplace_back();
            continue;
        }
        if (character == '\r') {
            continue;
        }
        const int code = decodeFontTextCode(font, value, characterIndex);
        const int glyphCode = resolveFontGlyphCode(font, code, fallbackCode);
        lines.back().push_back(&font.glyphs[static_cast<std::size_t>(glyphCode)]);
    }

    const int textBlockHeight = static_cast<int>(lines.size()) * font.height;
    const int horizontalGap = font.horizontalGap + letterSpacing;
    int verticalOffset = centerVertically ? std::max(0, (texture.height - textBlockHeight) / 2) : 0;
    if (centerVertically && definition.alignToFontPixels) {
        int visibleTop = textBlockHeight;
        int visibleBottom = -1;
        for (std::size_t lineIndex = 0; lineIndex < lines.size(); ++lineIndex) {
            for (const FontGlyph* glyph : lines[lineIndex]) {
                const int glyphWidth = glyph->right - glyph->left;
                for (int row = 0; row < font.height; ++row) {
                    const int sourceY = glyph->top + row;
                    if (sourceY < 0 || sourceY >= font.alphaImage.height ||
                        sourceY >= font.colorImage.height) {
                        continue;
                    }
                    for (int column = 0; column < glyphWidth; ++column) {
                        const int sourceX = glyph->left + column;
                        if (sourceX < 0 || sourceX >= font.alphaImage.width ||
                            sourceX >= font.colorImage.width) {
                            continue;
                        }
                        const std::size_t sourceOffset =
                            (static_cast<std::size_t>(sourceY) * font.alphaImage.width + sourceX) *
                            4;
                        if (font.alphaImage.rgba[sourceOffset] == 0) {
                            continue;
                        }
                        const int pixelY = static_cast<int>(lineIndex) * font.height + row;
                        visibleTop = std::min(visibleTop, pixelY);
                        visibleBottom = std::max(visibleBottom, pixelY);
                    }
                }
            }
        }
        if (visibleBottom >= visibleTop) {
            const int visibleHeight = visibleBottom - visibleTop + 1;
            verticalOffset = std::max(0, (texture.height - visibleHeight) / 2) - visibleTop;
        }
    }
    for (std::size_t lineIndex = 0; lineIndex < lines.size(); ++lineIndex) {
        const std::vector<const FontGlyph*>& line = lines[lineIndex];
        int lineWidth = 0;
        for (std::size_t glyphIndex = 0; glyphIndex < line.size(); ++glyphIndex) {
            lineWidth += line[glyphIndex]->right - line[glyphIndex]->left;
            if (glyphIndex + 1 < line.size()) {
                lineWidth += horizontalGap;
            }
        }
        lineWidth = std::max(0, lineWidth);
        const int remainingWidth = std::max(0, texture.width - lineWidth);
        int cursorX = x;
        if (definition.alignment == TextAlignment::Center ||
            definition.alignment == TextAlignment::CenterLeftBias) {
            cursorX += remainingWidth / 2;
        } else if (definition.alignment == TextAlignment::CenterRightBias) {
            cursorX += (remainingWidth + 1) / 2;
        } else if (definition.alignment == TextAlignment::Right) {
            cursorX += remainingWidth;
        }
        const int cursorY = y + verticalOffset + static_cast<int>(lineIndex) * font.height;

        for (const FontGlyph* glyph : line) {
            const int glyphWidth = glyph->right - glyph->left;
            for (int row = 0; row < font.height; ++row) {
                const int sourceY = glyph->top + row;
                if (sourceY < 0 || sourceY >= font.alphaImage.height ||
                    sourceY >= font.colorImage.height) {
                    continue;
                }
                for (int column = 0; column < glyphWidth; ++column) {
                    const int sourceX = glyph->left + column;
                    if (sourceX < 0 || sourceX >= font.colorImage.width ||
                        sourceX >= font.alphaImage.width || cursorX + column < 0 ||
                        cursorY + row < 0 || cursorX + column >= texture.width ||
                        cursorY + row >= texture.height) {
                        continue;
                    }
                    const std::size_t sourceOffset =
                        (static_cast<std::size_t>(sourceY) * font.alphaImage.width + sourceX) * 4;
                    const std::size_t colorOffset =
                        (static_cast<std::size_t>(sourceY) * font.colorImage.width + sourceX) * 4;
                    const std::size_t destinationOffset =
                        pixelOffset(texture, cursorX + column, cursorY + row);
                    if (!definition.useFontColor) {
                        texture.pixels[destinationOffset] = definition.color[0];
                        texture.pixels[destinationOffset + 1] = definition.color[1];
                        texture.pixels[destinationOffset + 2] = definition.color[2];
                    } else {
                        texture.pixels[destinationOffset] = font.colorImage.rgba[colorOffset];
                        texture.pixels[destinationOffset + 1] =
                            font.colorImage.rgba[colorOffset + 1];
                        texture.pixels[destinationOffset + 2] =
                            font.colorImage.rgba[colorOffset + 2];
                    }
                    texture.pixels[destinationOffset + 3] = static_cast<std::uint8_t>(
                        font.alphaImage.rgba[sourceOffset] * definition.color[3] / 255U);
                }
            }
            cursorX += glyphWidth + horizontalGap;
        }
    }
    texture.revision = ++revisionCounter;
    return true;
}

void ScriptRuntime::Impl::updateTextTextures(bool force) {
    if (!force && localState.get("refresh_strings") == 0.0) {
        return;
    }
    std::string vehicleName = scriptIdentity;
    if (!configuration.selectedRegistration.empty()) {
        vehicleName += " [" + configuration.selectedRegistration;
        if (!configuration.selectedVehicleNumber.empty() &&
            configuration.selectedVehicleNumber != configuration.selectedRegistration) {
            vehicleName += "/" + configuration.selectedVehicleNumber;
        }
        vehicleName += "]";
    } else if (!configuration.selectedVehicleNumber.empty()) {
        vehicleName += " [" + configuration.selectedVehicleNumber + "]";
    }
    const std::string traceName = "updateTextTextures: " + vehicleName;
    openbus::rendering::TraceScope trace("script", traceName.c_str());
    std::unordered_map<std::string, std::shared_ptr<FontAsset>> refreshFonts;
    for (auto& entry : textTextureDefinitions) {
        const int index = entry.first;
        TextTextureDefinition& definition = entry.second;
        const std::size_t byteSize =
            openbus::scripting::scriptTextureByteSize(definition.width, definition.height);
        if (!validTextureIndex(index) || byteSize == 0) {
            continue;
        }
        const auto existing = textTextures.find(index);
        const std::size_t oldBytes =
            existing == textTextures.end() ? 0U : existing->second.pixels.size();
        if (!canReplaceTextureBytes(oldBytes, byteSize)) {
            continue;
        }
        const std::string value = localState.getString(definition.variable);
        const bool fontNameChanged =
            !definition.hasRenderedValue || definition.font != definition.renderedFontName;
        if (definition.hasRenderedValue && value == definition.lastValue && !fontNameChanged &&
            definition.renderedFont != nullptr) {
            continue;
        }
        std::shared_ptr<FontAsset> font;
        if (fontNameChanged || definition.renderedFont == nullptr) {
            const auto [fontEntry, inserted] = refreshFonts.try_emplace(definition.font);
            if (inserted) {
                openbus::rendering::TraceScope fontTrace("script", "updateTextTextures.loadFont");
                fontEntry->second = loadFont(definition.font);
            }
            font = fontEntry->second;
        } else {
            font = definition.renderedFont;
        }
        const bool fontChanged = definition.renderedFont != font;
        if (definition.hasRenderedValue && value == definition.lastValue && !fontChanged) {
            definition.renderedFontName = definition.font;
            continue;
        }
        const std::string entryTraceName = "updateTextTextures: index " + std::to_string(index);
        openbus::rendering::TraceScope entryTrace("script", entryTraceName.c_str());
        definition.lastValue = value;
        definition.hasRenderedValue = true;
        definition.renderedFontName = definition.font;
        definition.renderedFont = font;
        ScriptTexture& texture = textTextures[index];
        texture.width = definition.width;
        texture.height = definition.height;
        {
            openbus::rendering::TraceScope clearTrace("script", "updateTextTextures.clear");
            clearTexture(texture);
        }
        const int maximumScale = 8;
        bool bitmapFontRendered = false;
        if (font != nullptr) {
            openbus::rendering::TraceScope bitmapTrace("script",
                                                       "updateTextTextures.drawBitmapFontText");
            bitmapFontRendered = drawBitmapFontText(texture, value, 0, 0, definition, *font);
        }
        if (!bitmapFontRendered && !value.empty()) {
            openbus::rendering::TraceScope bitmapTrace("script", "updateTextTextures.drawText");
            drawText(texture, value, 0, 0, definition.color, 0, maximumScale, definition.alignment,
                     true);
        } else if (!bitmapFontRendered) {
            texture.revision = ++revisionCounter;
        }
    }
    // Refresh_Strings is a one-shot request, consumed after the script pass
    // even if all configured strings were unchanged.
    localState.set("refresh_strings", 0.0);
}

bool ScriptRuntime::Impl::loadScriptTexture(int index, const std::string& requestedPath) {
    openbus::rendering::TraceScope trace("script", "ScriptRuntime.loadScriptTexture");
    if (!validTextureIndex(index)) {
        return false;
    }
    std::filesystem::path path;
    {
        openbus::rendering::TraceScope resolveTrace("script",
                                                    "ScriptRuntime.loadScriptTexture.resolve");
        path = openbus::assets::resolveReferencedPath(configuration.sourcePath, requestedPath);
    }
    openbus::rendering::Image image;
    bool imageLoaded = false;
    {
        openbus::rendering::TraceScope readTrace("script",
                                                 "ScriptRuntime.loadScriptTexture.readImage");
        imageLoaded = openbus::rendering::TextureLoader::readImage(path, image);
    }
    if (!imageLoaded || image.rgba.empty()) {
        return false;
    }
    const std::size_t byteSize =
        openbus::scripting::scriptTextureByteSize(image.width, image.height);
    const auto existing = scriptTextures.find(index);
    const std::size_t oldBytes =
        existing == scriptTextures.end() ? 0U : existing->second.pixels.size();
    if (byteSize == 0 || image.rgba.size() != byteSize ||
        !canReplaceTextureBytes(oldBytes, byteSize)) {
        return false;
    }
    ScriptTexture texture;
    texture.width = image.width;
    texture.height = image.height;
    texture.pixels = std::move(image.rgba);
    texture.revision = ++revisionCounter;
    scriptTextures[index] = std::move(texture);
    return true;
}

int ScriptRuntime::Impl::safeScriptTextureAction(lua_State* lua) {
    Impl* runtime = runtimeFor(lua);
    int index = -1;
    if (!popSystemTextureIndex(runtime, index)) {
        return 0;
    }
    ScriptTexture& texture = scriptTexture(runtime, index);
    texture.locked = true;
    texture.filtered = false;
    return 0;
}

int ScriptRuntime::Impl::safeScriptTextureNew(lua_State* lua) {
    Impl* runtime = runtimeFor(lua);
    int index = -1;
    if (!popSystemTextureIndex(runtime, index)) {
        return 0;
    }
    runtime->scriptTextures[index] = runtime->configuredScriptTexture(index);
    return 0;
}

int ScriptRuntime::Impl::safeScriptTextureLock(lua_State* lua) {
    Impl* runtime = runtimeFor(lua);
    int index = -1;
    if (popSystemTextureIndex(runtime, index)) {
        scriptTexture(runtime, index).locked = true;
    }
    return 0;
}

int ScriptRuntime::Impl::safeScriptTextureUnlock(lua_State* lua) {
    Impl* runtime = runtimeFor(lua);
    int index = -1;
    if (popSystemTextureIndex(runtime, index)) {
        scriptTexture(runtime, index).locked = false;
    }
    return 0;
}

int ScriptRuntime::Impl::safeScriptTextureFilter(lua_State* lua) {
    Impl* runtime = runtimeFor(lua);
    int index = -1;
    if (!popSystemTextureIndex(runtime, index)) {
        return 0;
    }
    ScriptTexture& texture = scriptTexture(runtime, index);
    if (!texture.locked) {
        if (!texture.filtered) {
            texture.filtered = true;
            texture.revision = ++runtime->revisionCounter;
        }
    }
    return 0;
}

int ScriptRuntime::Impl::safeScriptTextureColor(lua_State* lua) {
    Impl* runtime = runtimeFor(lua);
    const std::uint8_t blue = colorChannel(popSystemFloat(runtime));
    const std::uint8_t green = colorChannel(popSystemFloat(runtime));
    const std::uint8_t red = colorChannel(popSystemFloat(runtime));
    const std::uint8_t alpha = colorChannel(popSystemFloat(runtime));
    int index = -1;
    if (popSystemTextureIndex(runtime, index)) {
        scriptTexture(runtime, index).color = {alpha, red, green, blue};
    }
    return 0;
}

int ScriptRuntime::Impl::safeScriptTexturePixel(lua_State* lua) {
    Impl* runtime = runtimeFor(lua);
    int y = 0;
    int x = 0;
    int index = -1;
    const bool validY = popSystemInt(runtime, y);
    const bool validX = popSystemInt(runtime, x);
    const bool validIndex = popSystemTextureIndex(runtime, index);
    if (validY && validX && validIndex) {
        runtime->setPixel(scriptTexture(runtime, index), x, y);
    }
    return 0;
}

int ScriptRuntime::Impl::safeScriptTextureReadPixel(lua_State* lua) {
    Impl* runtime = runtimeFor(lua);
    int y = 0;
    int x = 0;
    int index = -1;
    const bool validY = popSystemInt(runtime, y);
    const bool validX = popSystemInt(runtime, x);
    const bool validIndex = popSystemTextureIndex(runtime, index);
    if (!validY || !validX || !validIndex) {
        return 0;
    }
    ScriptTexture& texture = scriptTexture(runtime, index);
    if (x >= 0 && y >= 0 && x < texture.width && y < texture.height) {
        const std::size_t offset = pixelOffset(texture, x, y);
        texture.color = {texture.pixels[offset + 3], texture.pixels[offset],
                         texture.pixels[offset + 1], texture.pixels[offset + 2]};
    }
    return 0;
}

int ScriptRuntime::Impl::safeScriptTextureRect(lua_State* lua) {
    Impl* runtime = runtimeFor(lua);
    int y2 = 0;
    int x2 = 0;
    int y1 = 0;
    int x1 = 0;
    int index = -1;
    const bool validY2 = popSystemInt(runtime, y2);
    const bool validX2 = popSystemInt(runtime, x2);
    const bool validY1 = popSystemInt(runtime, y1);
    const bool validX1 = popSystemInt(runtime, x1);
    const bool validIndex = popSystemTextureIndex(runtime, index);
    if (validY2 && validX2 && validY1 && validX1 && validIndex) {
        runtime->fillRect(scriptTexture(runtime, index), x1, y1, x2, y2);
    }
    return 0;
}

int ScriptRuntime::Impl::safeScriptTextureText(lua_State* lua) {
    Impl* runtime = runtimeFor(lua);
    int letterSpacing = 0;
    const bool validSpacing = popSystemInt(runtime, letterSpacing);
    const bool fullColor = popSystemFloat(runtime) != 0.0F;
    int fontIndex = -1;
    const bool validFont = popSystemInt(runtime, fontIndex);
    int y = 0;
    int x = 0;
    int index = -1;
    const bool validY = popSystemInt(runtime, y);
    const bool validX = popSystemInt(runtime, x);
    const bool validIndex = popSystemTextureIndex(runtime, index);
    const std::string value = popSystemString(runtime);
    if (validFont && validSpacing && validY && validX && validIndex && validDrawingOrigin(x) &&
        validDrawingOrigin(y) && letterSpacing >= -openbus::scripting::maxScriptTextureDimension &&
        letterSpacing <= openbus::scripting::maxScriptTextureDimension &&
        value.size() <= openbus::scripting::maxScriptTextLength) {
        runtime->drawScriptText(index, x, y, fontIndex, fullColor, letterSpacing, value);
    }
    return 0;
}

int ScriptRuntime::Impl::safeScriptTextureCopyColor(lua_State* lua) {
    Impl* runtime = runtimeFor(lua);
    int destination = -1;
    int origin = -1;
    const bool validDestination = popSystemTextureIndex(runtime, destination);
    const bool validOrigin = popSystemTextureIndex(runtime, origin);
    if (validDestination && validOrigin) {
        scriptTexture(runtime, destination).color = scriptTexture(runtime, origin).color;
    }
    return 0;
}

int ScriptRuntime::Impl::safeScriptTextureLoad(lua_State* lua) {
    Impl* runtime = runtimeFor(lua);
    int index = -1;
    const bool validIndex = popSystemTextureIndex(runtime, index);
    const std::string path = popSystemString(runtime);
    if (validIndex) {
        runtime->loadScriptTexture(index, path);
    }
    return 0;
}

int ScriptRuntime::Impl::safeScriptTextureChannel(lua_State* lua, std::size_t channel) {
    Impl* runtime = runtimeFor(lua);
    int index = -1;
    if (!popSystemTextureIndex(runtime, index)) {
        return returnSystemFloat(lua, 0.0);
    }
    const ScriptTexture& texture = scriptTexture(runtime, index);
    return returnSystemFloat(lua, texture.color[channel]);
}

int ScriptRuntime::Impl::safeScriptTextureRed(lua_State* lua) {
    return safeScriptTextureChannel(lua, 1);
}

int ScriptRuntime::Impl::safeScriptTextureGreen(lua_State* lua) {
    return safeScriptTextureChannel(lua, 2);
}

int ScriptRuntime::Impl::safeScriptTextureBlue(lua_State* lua) {
    return safeScriptTextureChannel(lua, 3);
}

int ScriptRuntime::Impl::safeScriptTextureAlpha(lua_State* lua) {
    return safeScriptTextureChannel(lua, 0);
}

int ScriptRuntime::Impl::safeFontIndex(lua_State* lua) {
    Impl* runtime = runtimeFor(lua);
    const std::string name = popSystemString(runtime);
    return returnSystemFloat(lua, static_cast<float>(runtime->scriptFontIndex(name)));
}

int ScriptRuntime::Impl::safeTextLength(lua_State* lua) {
    Impl* runtime = runtimeFor(lua);
    int fontIndex = -1;
    const bool validFont = popSystemInt(runtime, fontIndex);
    const std::string value = popSystemString(runtime);
    return returnSystemFloat(lua, validFont ? runtime->scriptTextLength(fontIndex, value) : 0.0F);
}

int ScriptRuntime::Impl::scriptFontIndex(const std::string& name) {
    const std::string normalizedName = lower(name);
    const auto font = loadFont(name);
    if (!font) {
        if (warnedMissingFontHandles.insert(normalizedName).second) {
            log(LogLevel::Warning, "Script font not found: " + name);
        }
        return -1;
    }
    warnedMissingFontHandles.erase(normalizedName);
    const auto found = std::find(scriptFontNames.begin(), scriptFontNames.end(), normalizedName);
    if (found != scriptFontNames.end()) {
        const auto index = static_cast<std::size_t>(found - scriptFontNames.begin());
        scriptFonts[index] = font;
        return static_cast<int>(index);
    }
    scriptFonts.push_back(font);
    scriptFontNames.push_back(normalizedName);
    return static_cast<int>(scriptFonts.size() - 1);
}

void ScriptRuntime::Impl::drawScriptText(int index, int x, int y, int fontIndex, bool fullColor,
                                         int letterSpacing, const std::string& value) {
    openbus::rendering::TraceScope trace("script", "ScriptRuntime.drawScriptText");
    if (fontIndex < 0 || static_cast<std::size_t>(fontIndex) >= scriptFonts.size() ||
        static_cast<std::size_t>(fontIndex) >= scriptFontNames.size()) {
        log(LogLevel::Warning, "Invalid script font index: " + std::to_string(fontIndex));
        return;
    }
    const std::string& fontName = scriptFontNames[static_cast<std::size_t>(fontIndex)];
    const auto font = loadFont(fontName);
    if (!font) {
        if (warnedMissingFontHandles.insert(fontName).second) {
            log(LogLevel::Warning, "Script font no longer available: " + fontName);
        }
        scriptFonts[static_cast<std::size_t>(fontIndex)].reset();
        return;
    }
    warnedMissingFontHandles.erase(fontName);
    scriptFonts[static_cast<std::size_t>(fontIndex)] = font;
    ScriptTexture& texture = scriptTextures[index];
    TextTextureDefinition definition;
    definition.alignment = TextAlignment::Left;
    definition.useFontColor = fullColor;
    definition.color = {texture.color[1], texture.color[2], texture.color[3], texture.color[0]};
    drawBitmapFontText(texture, value, x, y, definition, *font, false, letterSpacing);
}

float ScriptRuntime::Impl::scriptTextLength(int fontIndex, const std::string& value) {
    if (fontIndex < 0 || static_cast<std::size_t>(fontIndex) >= scriptFonts.size() ||
        static_cast<std::size_t>(fontIndex) >= scriptFontNames.size()) {
        log(LogLevel::Warning,
            "Invalid script font index for TextLength: " + std::to_string(fontIndex));
        return 0.0F;
    }
    const std::string& fontName = scriptFontNames[static_cast<std::size_t>(fontIndex)];
    const auto loadedFont = loadFont(fontName);
    if (!loadedFont) {
        if (warnedMissingFontHandles.insert(fontName).second) {
            log(LogLevel::Warning, "Script font no longer available: " + fontName);
        }
        scriptFonts[static_cast<std::size_t>(fontIndex)].reset();
        return 0.0F;
    }
    warnedMissingFontHandles.erase(fontName);
    scriptFonts[static_cast<std::size_t>(fontIndex)] = loadedFont;
    const FontAsset& font = *loadedFont;
    const int fallbackCode = fontFallbackGlyphCode(font);
    if (fallbackCode < 0) {
        return 0.0F;
    }
    int widestLineWidth = 0;
    int lineWidth = 0;
    int lineGlyphCount = 0;
    for (std::size_t characterIndex = 0; characterIndex < value.size(); ++characterIndex) {
        const unsigned char character = static_cast<unsigned char>(value[characterIndex]);
        if (character == '@' || character == '\n') {
            widestLineWidth =
                std::max(widestLineWidth,
                         std::max(0, lineWidth - (lineGlyphCount == 0 ? 0 : font.horizontalGap)));
            lineWidth = 0;
            lineGlyphCount = 0;
            continue;
        }
        if (character == '\r') {
            continue;
        }
        const int code = decodeFontTextCode(font, value, characterIndex);
        const int glyphCode = resolveFontGlyphCode(font, code, fallbackCode);
        const FontGlyph& glyph = font.glyphs[static_cast<std::size_t>(glyphCode)];
        lineWidth += glyph.right - glyph.left + font.horizontalGap;
        ++lineGlyphCount;
    }
    widestLineWidth = std::max(
        widestLineWidth, std::max(0, lineWidth - (lineGlyphCount == 0 ? 0 : font.horizontalGap)));
    return static_cast<float>(widestLineWidth);
}

bool ScriptRuntime::Impl::copyScriptTexture(int index,
                                            ScriptRuntime::ScriptTextureSnapshot& snapshot) const {
    const auto found = scriptTextures.find(index);
    if (found == scriptTextures.end()) {
        return false;
    }
    snapshot.width = found->second.width;
    snapshot.height = found->second.height;
    snapshot.pixels = found->second.pixels;
    snapshot.filtered = found->second.filtered;
    snapshot.revision = found->second.revision;
    return true;
}

bool ScriptRuntime::Impl::copyTextTexture(int index,
                                          ScriptRuntime::ScriptTextureSnapshot& snapshot) const {
    const auto found = textTextures.find(index);
    if (found == textTextures.end()) {
        return false;
    }
    snapshot.width = found->second.width;
    snapshot.height = found->second.height;
    snapshot.pixels = found->second.pixels;
    snapshot.filtered = found->second.filtered;
    snapshot.revision = found->second.revision;
    return true;
}

bool ScriptRuntime::Impl::copyScriptTextureIfChanged(
    int index, std::uint64_t knownRevision, ScriptRuntime::ScriptTextureSnapshot& snapshot) const {
    const auto found = scriptTextures.find(index);
    if (found == scriptTextures.end()) {
        return false;
    }
    snapshot.width = found->second.width;
    snapshot.height = found->second.height;
    snapshot.filtered = found->second.filtered;
    snapshot.revision = found->second.revision;
    if (snapshot.revision == knownRevision) {
        std::vector<std::uint8_t>().swap(snapshot.pixels);
    } else {
        snapshot.pixels = found->second.pixels;
    }
    return true;
}

bool ScriptRuntime::Impl::copyTextTextureIfChanged(
    int index, std::uint64_t knownRevision, ScriptRuntime::ScriptTextureSnapshot& snapshot) const {
    const auto found = textTextures.find(index);
    if (found == textTextures.end()) {
        return false;
    }
    snapshot.width = found->second.width;
    snapshot.height = found->second.height;
    snapshot.filtered = found->second.filtered;
    snapshot.revision = found->second.revision;
    if (snapshot.revision == knownRevision) {
        std::vector<std::uint8_t>().swap(snapshot.pixels);
    } else {
        snapshot.pixels = found->second.pixels;
    }
    return true;
}
