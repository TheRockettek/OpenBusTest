#include "config/ConfigurationParser.h"

#include "core/Logger.h"
#include "core/PerfTrace.h"
#include "core/Utf8Path.h"
#include "core/Utf8Text.h"

#include <array>
#include <charconv>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <mutex>
#include <string_view>
#include <system_error>
#include <unordered_set>

namespace openbus::config {

namespace {
constexpr std::size_t MAX_CONFIG_RECORDS = 1'000'000;
Logger configurationLog("Configuration");
std::mutex unhandledTagMutex;
std::unordered_set<std::string> loggedUnhandledTags;
std::mutex tagStatusMutex;
std::unordered_set<std::string> loggedTagStatuses;

bool decodeUtf16(std::string_view bytes, bool littleEndian, std::string& output) {
    if (bytes.size() % 2 != 0) {
        return false;
    }

    output.clear();
    output.reserve(bytes.size());
    const auto readCodeUnit = [&](std::size_t offset) {
        const auto first = static_cast<std::uint8_t>(bytes[offset]);
        const auto second = static_cast<std::uint8_t>(bytes[offset + 1]);
        return static_cast<std::uint16_t>(littleEndian
                                              ? first | (static_cast<std::uint16_t>(second) << 8U)
                                              : (static_cast<std::uint16_t>(first) << 8U) | second);
    };

    for (std::size_t offset = 0; offset < bytes.size(); offset += 2) {
        const std::uint16_t first = readCodeUnit(offset);
        std::uint32_t codePoint = first;
        if (first >= 0xD800U && first <= 0xDBFFU) {
            if (offset + 3 >= bytes.size()) {
                return false;
            }
            const std::uint16_t second = readCodeUnit(offset + 2);
            if (second < 0xDC00U || second > 0xDFFFU) {
                return false;
            }
            codePoint = 0x10000U + ((static_cast<std::uint32_t>(first) - 0xD800U) << 10U) +
                        (static_cast<std::uint32_t>(second) - 0xDC00U);
            offset += 2;
        } else if (first >= 0xDC00U && first <= 0xDFFFU) {
            return false;
        }
        if (codePoint == 0) {
            return false;
        }
        openbus::appendUtf8(output, codePoint);
    }
    return true;
}
} // namespace

std::string trim(const std::string& value) {
    // CFG payloads are line-oriented, so whitespace is removed before parsing
    // keywords, numbers, and variable names.
    const std::size_t first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return {};
    }
    const std::size_t last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1);
}

std::string lower(std::string value) {
    for (char& character : value) {
        character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));
    }
    return value;
}

bool isConfigurationIdentifier(const std::string& value) {
    if (value.empty() ||
        !(std::isalpha(static_cast<unsigned char>(value.front())) || value.front() == '_')) {
        return false;
    }
    return std::all_of(value.begin() + 1, value.end(), [](unsigned char character) {
        return std::isalnum(character) || character == '_';
    });
}

bool parseInt(const std::string& value, int& result) {
    const std::string normalized = trim(value);
    if (normalized.empty()) {
        return false;
    }

    const char* begin = normalized.data();
    const char* end = begin + normalized.size();
    if (*begin == '+') {
        ++begin;
    }
    if (begin == end) {
        return false;
    }

    int parsed = 0;
    const auto conversion = std::from_chars(begin, end, parsed, 10);
    if (conversion.ec != std::errc() || conversion.ptr != end) {
        return false;
    }
    result = parsed;
    return true;
}

bool parseDouble(const std::string& value, double& result) {
    const std::string normalized = trim(value);
    if (normalized.empty()) {
        return false;
    }

    const char* begin = normalized.data();
    const char* end = begin + normalized.size();
    if (*begin == '+') {
        ++begin;
    }
    if (begin == end) {
        return false;
    }

    double parsed = 0.0;
    const auto conversion = std::from_chars(begin, end, parsed);
    if (conversion.ec != std::errc() || conversion.ptr != end || !std::isfinite(parsed)) {
        return false;
    }
    result = parsed;
    return true;
}

bool parseFloat(const std::string& value, float& result) {
    double parsed = 0.0;
    if (!parseDouble(value, parsed)) {
        return false;
    }
    const float singlePrecision = static_cast<float>(parsed);
    if (!std::isfinite(singlePrecision)) {
        return false;
    }
    result = singlePrecision;
    return true;
}

void logUnhandledConfigurationTag(const std::string& format,
                                  const std::filesystem::path& sourcePath, std::size_t line,
                                  const std::string& tag, const std::string& disposition) {
    std::error_code error;
    std::filesystem::path normalizedPath = std::filesystem::weakly_canonical(sourcePath, error);
    if (error) {
        normalizedPath = std::filesystem::absolute(sourcePath, error).lexically_normal();
        if (error) {
            normalizedPath = sourcePath.lexically_normal();
        }
    }
    const std::string location = openbus::pathToUtf8(normalizedPath);
    const std::string key =
        format + "\n" + location + "\n" + std::to_string(line) + "\n" + tag + "\n" + disposition;
    {
        std::lock_guard<std::mutex> lock(unhandledTagMutex);
        if (!loggedUnhandledTags.insert(key).second) {
            return;
        }
    }
    configurationLog.Warning("Unhandled configuration tag [" + tag + "]: " + disposition + " in " +
                             format + " file=" + location + " line=" + std::to_string(line));
}

void logConfigurationTagStatus(const std::string& format, const std::filesystem::path& sourcePath,
                               std::size_t line, const std::string& tag,
                               ConfigurationTagStatus status, const std::string& detail) {
    const char* statusText = "unknown";
    LogLevel level = LogLevel::Warning;
    switch (status) {
    case ConfigurationTagStatus::Active:
        statusText = "recognized and active";
        level = LogLevel::Info;
        break;
    case ConfigurationTagStatus::Ignored:
        statusText = "recognized but ignored";
        level = LogLevel::Info;
        break;
    case ConfigurationTagStatus::Unknown:
        statusText = "unknown";
        break;
    }

    const std::string key = format + "\n" + tag + "\n" + statusText + "\n" + detail;
    {
        std::lock_guard<std::mutex> lock(tagStatusMutex);
        if (!loggedTagStatuses.insert(key).second) {
            return;
        }
    }

    std::error_code error;
    std::filesystem::path normalizedPath = std::filesystem::weakly_canonical(sourcePath, error);
    if (error) {
        normalizedPath = std::filesystem::absolute(sourcePath, error).lexically_normal();
        if (error) {
            normalizedPath = sourcePath.lexically_normal();
        }
    }
    const std::string location = openbus::pathToUtf8(normalizedPath);

    configurationLog.Log(level, "Configuration tag [" + tag + "] " + statusText + ": " + detail +
                                    " in " + format + " file=" + location +
                                    " line=" + std::to_string(line));
}

bool Line::isKeyword() const {
    // Keywords are preserved exactly as bracketed lines so ordinary payloads
    // beginning with similar text are not misclassified.
    return raw.size() >= 3 && raw.front() == '[' && raw.back() == ']' && raw == text;
}

std::string Line::keyword() const {
    if (!isKeyword()) {
        return {};
    }
    return text.substr(1, text.size() - 2);
}

Reader::Reader(const std::filesystem::path& path) {
    openbus::rendering::TraceScope trace("filesystem", "ConfigurationParser.Reader.open");
    input_.open(path, std::ios::binary);
    if (!input_.is_open()) {
        errorMessage_ = "Could not open configuration file";
        return;
    }

    std::array<char, 2> bom{};
    input_.read(bom.data(), static_cast<std::streamsize>(bom.size()));
    if (input_.gcount() == static_cast<std::streamsize>(bom.size()) &&
        ((static_cast<unsigned char>(bom[0]) == 0xFFU &&
          static_cast<unsigned char>(bom[1]) == 0xFEU) ||
         (static_cast<unsigned char>(bom[0]) == 0xFEU &&
          static_cast<unsigned char>(bom[1]) == 0xFFU))) {
        const bool littleEndian = static_cast<unsigned char>(bom[0]) == 0xFFU;
        const std::string encoded =
            std::string(std::istreambuf_iterator<char>{input_}, std::istreambuf_iterator<char>{});
        std::string decoded;
        if (!decodeUtf16(encoded, littleEndian, decoded)) {
            errorMessage_ = "Configuration file contains invalid UTF-16 data";
            input_.close();
            return;
        }
        decodedInput_.str(std::move(decoded));
        stream_ = &decodedInput_;
        return;
    }

    input_.clear();
    input_.seekg(0, std::ios::beg);
    if (!input_) {
        errorMessage_ = "Could not read configuration file";
    }
}

Reader::Reader(std::istream& input) : stream_(&input) {}

bool Reader::isOpen() const {
    if (!errorMessage_.empty()) {
        return false;
    }
    return stream_ != nullptr ? static_cast<bool>(*stream_) : input_.is_open();
}

const std::string& Reader::errorMessage() const noexcept {
    return errorMessage_;
}

bool Reader::readFailed() const noexcept {
    return stream_ != nullptr ? stream_->bad() : input_.bad();
}

bool Reader::readRaw(Line& line, bool skipBlank, bool honorDisabled) {
    // Skip disabled sections and, for ordinary records, blank lines while
    // retaining source line numbers for useful diagnostics.
    std::string raw;
    std::istream& source = stream_ != nullptr ? *stream_ : input_;
    while (std::getline(source, raw)) {
        ++nextLineNumber_;
        if (nextLineNumber_ == 1 && raw.starts_with("\xEF\xBB\xBF")) {
            raw.erase(0, 3);
        }
        if (!raw.empty() && raw.back() == '\r') {
            raw.pop_back();
        }
        raw = openbus::decodeUtf8OrWindows1252(std::move(raw));
        const std::string text = trim(raw);
        if (honorDisabled && text == "-<DISABLED>-") {
            disabled_ = true;
            continue;
        }
        if (honorDisabled && text == "-<ENABLED>-") {
            disabled_ = false;
            continue;
        }
        if ((honorDisabled && disabled_) || (skipBlank && text.empty())) {
            continue;
        }
        line = {nextLineNumber_, raw, text};
        return true;
    }
    return false;
}

bool Reader::next(Line& line) {
    if (hasPushback_) {
        line = pushback_;
        hasPushback_ = false;
        return true;
    }
    return readRaw(line);
}

bool Reader::nextRawLine(Line& line) {
    if (hasPushback_) {
        line = pushback_;
        hasPushback_ = false;
        return true;
    }
    return readRaw(line, false, false);
}

bool Reader::nextIncludingBlank(Line& line) {
    if (hasPushback_) {
        line = pushback_;
        hasPushback_ = false;
        return true;
    }
    return readRaw(line, false);
}

void Reader::pushBack(Line line) {
    pushback_ = std::move(line);
    hasPushback_ = true;
}

void Reader::skipSectionPayload() {
    Line line;
    while (nextIncludingBlank(line)) {
        if (line.isKeyword()) {
            pushBack(std::move(line));
            return;
        }
    }
}

bool Reader::readPayload(Line& line, ConfigurationDiagnostics& diagnostics,
                         const std::string& ownerKeyword) {
    // A keyword where a payload is expected belongs to the next record, so it is
    // pushed back after reporting the malformed current record.
    if (!next(line)) {
        diagnostics.error(nextLineNumber_, ownerKeyword, "missing value at end of file");
        return false;
    }
    if (line.isKeyword()) {
        diagnostics.error(line.number, ownerKeyword, "expected a value before " + line.text);
        pushBack(std::move(line));
        return false;
    }
    return true;
}

bool Reader::readPayloads(std::size_t count, std::vector<std::string>& values,
                          ConfigurationDiagnostics& diagnostics, const std::string& ownerKeyword) {
    values.clear();
    if (count > MAX_CONFIG_RECORDS) {
        diagnostics.error(nextLineNumber_, ownerKeyword, "entry count is too large");
        return false;
    }
    values.reserve(count);
    for (std::size_t index = 0; index < count; ++index) {
        Line line;
        if (!readPayload(line, diagnostics, ownerKeyword)) {
            return false;
        }
        values.push_back(line.text);
    }
    return true;
}

} // namespace openbus::config
