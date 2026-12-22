#pragma once

#include "config/ConfigurationTypes.h"

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace openbus::config {

struct Line {
    std::size_t number = 0;
    std::string raw;
    std::string text;

    bool isKeyword() const;
    std::string keyword() const;
};

class Reader {
  public:
    // Path input accepts UTF-8, Windows-1252, and BOM-marked UTF-16.
    explicit Reader(const std::filesystem::path& path);
    explicit Reader(std::istream& input);

    bool isOpen() const;
    // Returns the reason path input could not be opened or decoded.
    [[nodiscard]] const std::string& errorMessage() const noexcept;
    [[nodiscard]] bool readFailed() const noexcept;
    bool next(Line& line);
    bool nextIncludingBlank(Line& line);
    // Reads every decoded line, including blank lines and disabled-section markers.
    bool nextRawLine(Line& line);
    void pushBack(Line line);
    // Discard a section's payload while leaving its next bracketed header unread.
    void skipSectionPayload();

    bool readPayload(Line& line, ConfigurationDiagnostics& diagnostics,
                     const std::string& ownerKeyword);
    bool readPayloads(std::size_t count, std::vector<std::string>& values,
                      ConfigurationDiagnostics& diagnostics, const std::string& ownerKeyword);

  private:
    bool readRaw(Line& line, bool skipBlank = true, bool honorDisabled = true);

    std::ifstream input_;
    std::istringstream decodedInput_;
    std::istream* stream_ = nullptr;
    std::string errorMessage_;
    std::size_t nextLineNumber_ = 0;
    bool disabled_ = false;
    bool hasPushback_ = false;
    Line pushback_;
};

std::string trim(const std::string& value);
std::string lower(std::string value);
bool isConfigurationIdentifier(const std::string& value);
bool parseInt(const std::string& value, int& result);
bool parseDouble(const std::string& value, double& result);
bool parseFloat(const std::string& value, float& result);
void logUnhandledConfigurationTag(const std::string& format,
                                  const std::filesystem::path& sourcePath, std::size_t line,
                                  const std::string& tag,
                                  const std::string& disposition = "unknown");
enum class ConfigurationTagStatus { Active, Ignored, Unknown };
void logConfigurationTagStatus(const std::string& format, const std::filesystem::path& sourcePath,
                               std::size_t line, const std::string& tag,
                               ConfigurationTagStatus status, const std::string& detail);

} // namespace openbus::config
