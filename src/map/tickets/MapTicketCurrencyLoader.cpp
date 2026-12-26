#include "map/MapConfigLoader.h"
#include "map/MapConfigLoaderInternal.h"
#include "map/traffic/MapAiTrafficLoaderInternal.h"

#include "core/Utf8Path.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace openbus::map {
using detail::decodeText;
using detail::isSectionHeaderLine;
using detail::lowerAscii;
using detail::parseInteger;
using detail::parseReal;
using detail::splitLines;
using detail::trim;
using openbus::pathToUtf8;

MapTicketPackDefinition loadMapTicketPackDefinition(const std::filesystem::path& ticketPackPath) {
    if (!std::filesystem::is_regular_file(ticketPackPath)) {
        throw std::runtime_error("Ticket pack is missing: " + pathToUtf8(ticketPackPath));
    }
    const std::vector<std::string> lines = splitLines(decodeText(ticketPackPath));
    MapTicketPackDefinition definition;
    const auto unquote = [](std::string field) {
        if (field.size() >= 2 && field.front() == '"' && field.back() == '"') {
            field = field.substr(1, field.size() - 2);
        }
        return field;
    };
    const auto readFields = [&](std::size_t lineIndex) {
        std::vector<std::string> fields;
        std::size_t next = lineIndex + 1;
        while (next < lines.size() && !isSectionHeaderLine(trim(lines[next]))) {
            const std::string field = trim(lines[next++]);
            if (field.empty() || field.starts_with("#") || field.starts_with(";") ||
                field.starts_with("//")) {
                continue;
            }
            fields.push_back(field);
        }
        return std::pair{std::move(fields), next};
    };
    for (std::size_t lineIndex = 0; lineIndex < lines.size(); ++lineIndex) {
        const std::string section = lowerAscii(trim(lines[lineIndex]));
        if (section == "[ticketpack]") {
            auto [fields, next] = readFields(lineIndex);
            std::array<double, 4> values{};
            const std::size_t fieldCount = std::min(fields.size(), values.size());
            bool valid = !fields.empty();
            for (std::size_t field = 0; field < fieldCount; ++field) {
                valid = parseReal(fields[field], values[field]) && values[field] >= 0.0 &&
                        values[field] <= 1.0 && valid;
            }
            if (fields.size() == 1 && valid) {
                definition.ticketBuyProbability = values[0];
            } else if (fields.size() == values.size() && valid) {
                definition.stamperProbability = values[0];
                definition.ticketBuyProbability = values[1];
                definition.chattiness = values[2];
                definition.whingeProbability = values[3];
            } else {
                definition.diagnostics.warning(lineIndex + 1, "ticketpack",
                                               "invalid or incomplete ticket-pack properties in " +
                                                   pathToUtf8(ticketPackPath.filename()));
            }
            if (next > lineIndex + 1) {
                lineIndex = next - 1;
            }
        } else if (section == "[ticket]") {
            auto [fields, next] = readFields(lineIndex);
            MapTicketDefinition ticket;
            bool valid = false;
            if (fields.size() == 7) {
                valid = !fields[0].empty() && !fields[1].empty() &&
                        parseInteger(fields[2], ticket.maxStations) && ticket.maxStations >= 0 &&
                        parseReal(fields[3], ticket.ageMin) && ticket.ageMin >= 0.0 &&
                        parseReal(fields[4], ticket.ageMax) && ticket.ageMax >= ticket.ageMin &&
                        parseReal(fields[5], ticket.value) && ticket.value >= 0.0 &&
                        ticket.value <= static_cast<double>((std::numeric_limits<float>::max)());
                if (valid) {
                    ticket.name = unquote(std::move(fields[0]));
                    ticket.englishName = unquote(std::move(fields[1]));
                    ticket.displayString = unquote(std::move(fields[6]));
                    ticket.displayValue = ticket.displayString;
                }
            } else if (fields.size() == 4) {
                valid = !fields[0].empty() && parseReal(fields[2], ticket.value) &&
                        ticket.value >= 0.0 &&
                        ticket.value <= static_cast<double>((std::numeric_limits<float>::max)()) &&
                        parseInteger(fields[3], ticket.type) && ticket.type >= 0;
                if (valid) {
                    ticket.name = unquote(std::move(fields[0]));
                    ticket.displayValue = unquote(std::move(fields[1]));
                    ticket.displayString = ticket.displayValue;
                    ticket.englishName = ticket.name;
                }
            }
            if (valid) {
                definition.tickets.push_back(std::move(ticket));
            } else {
                definition.diagnostics.warning(lineIndex + 1, "ticket",
                                               "invalid or incomplete ticket entry in " +
                                                   pathToUtf8(ticketPackPath.filename()));
            }
            if (next > lineIndex + 1) {
                lineIndex = next - 1;
            }
        } else if (isSectionHeaderLine(section)) {
            definition.diagnostics.warning(lineIndex + 1, section.substr(1, section.size() - 2),
                                           "unsupported ticket-pack section");
        } else {
            continue;
        }
    }
    return definition;
}

MapCurrencyDefinition loadMapCurrencyDefinition(const std::filesystem::path& currencyPath) {
    if (!std::filesystem::is_regular_file(currencyPath)) {
        throw std::runtime_error("Currency configuration is missing: " + pathToUtf8(currencyPath));
    }
    const std::vector<std::string> lines = splitLines(decodeText(currencyPath));
    const auto isTemplatePlaceholder = [](const std::string& value) {
        const std::string field = trim(value);
        return field.size() >= 2 && field.front() == '{' && field.back() == '}';
    };
    MapCurrencyDefinition definition;
    for (std::size_t lineIndex = 0; lineIndex < lines.size(); ++lineIndex) {
        const std::string section = lowerAscii(trim(lines[lineIndex]));
        if (section == "[currency]") {
            std::size_t next = lineIndex + 1;
            while (next < lines.size() && trim(lines[next]).empty()) {
                ++next;
            }
            if (next + 1 < lines.size() && !isSectionHeaderLine(trim(lines[next])) &&
                !isSectionHeaderLine(trim(lines[next + 1]))) {
                const std::string name = trim(lines[next]);
                const std::string mode = trim(lines[next + 1]);
                if (!isTemplatePlaceholder(name) || !isTemplatePlaceholder(mode)) {
                    definition.name = name;
                    definition.mode = mode;
                }
                lineIndex = next + 1;
            } else {
                definition.diagnostics.warning(lineIndex + 1, "currency",
                                               "incomplete currency header in " +
                                                   pathToUtf8(currencyPath.filename()));
            }
        } else if (section == "[coin]" || section == "[bill]") {
            std::size_t next = lineIndex + 1;
            while (next < lines.size() && trim(lines[next]).empty()) {
                ++next;
            }
            double value = 0.0;
            if (next + 1 < lines.size() && !isSectionHeaderLine(trim(lines[next])) &&
                !isSectionHeaderLine(trim(lines[next + 1]))) {
                const std::string modelPath = trim(lines[next]);
                const std::string valueText = trim(lines[next + 1]);
                if (isTemplatePlaceholder(modelPath) && isTemplatePlaceholder(valueText)) {
                    lineIndex = next + 1;
                    continue;
                }
                if (parseReal(valueText, value) && value > 0.0 &&
                    value <= static_cast<double>((std::numeric_limits<float>::max)())) {
                    auto& items = section == "[coin]" ? definition.coins : definition.bills;
                    items.push_back({modelPath, value});
                    lineIndex = next + 1;
                    continue;
                }
            }
            const std::string keyword = section == "[coin]" ? "coin" : "bill";
            definition.diagnostics.warning(lineIndex + 1, keyword,
                                           "invalid or incomplete " + keyword + " entry in " +
                                               pathToUtf8(currencyPath.filename()));
        } else if (isSectionHeaderLine(section)) {
            definition.diagnostics.warning(lineIndex + 1, section.substr(1, section.size() - 2),
                                           "unsupported currency section");
        }
    }
    return definition;
}

} // namespace openbus::map
