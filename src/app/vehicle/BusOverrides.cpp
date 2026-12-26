#include "app/vehicle/BusOverrides.h"

#include "core/AtomicFile.h"

#include <algorithm>
#include <charconv>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <unordered_set>
#include <variant>

namespace openbus::app {
namespace {

struct JsonValue {
    using Array = std::vector<JsonValue>;
    using Object = std::map<std::string, JsonValue>;
    using Value = std::variant<std::nullptr_t, bool, double, std::string, Array, Object>;
    Value value;
};

class JsonParser {
  public:
    explicit JsonParser(std::string_view input) : input_(input) {}

    JsonValue parse() {
        JsonValue value = parseValue(0);
        skipWhitespace();
        if (position_ != input_.size()) {
            fail("unexpected content after the root value");
        }
        return value;
    }

  private:
    [[noreturn]] void fail(const char* message) const {
        throw std::runtime_error("Invalid bus override JSON at byte " + std::to_string(position_) +
                                 ": " + message);
    }

    void skipWhitespace() {
        while (position_ < input_.size() &&
               (input_[position_] == ' ' || input_[position_] == '\t' ||
                input_[position_] == '\r' || input_[position_] == '\n')) {
            ++position_;
        }
    }

    bool consume(char expected) {
        skipWhitespace();
        if (position_ < input_.size() && input_[position_] == expected) {
            ++position_;
            return true;
        }
        return false;
    }

    void expect(char expected) {
        if (!consume(expected)) {
            fail("unexpected token");
        }
    }

    JsonValue parseValue(std::size_t depth) {
        if (depth > 48) {
            fail("maximum nesting depth exceeded");
        }
        skipWhitespace();
        if (position_ == input_.size()) {
            fail("expected a value");
        }
        switch (input_[position_]) {
        case '{':
            return {parseObject(depth + 1)};
        case '[':
            return {parseArray(depth + 1)};
        case '"':
            return {parseString()};
        case 't':
            parseLiteral("true");
            return {true};
        case 'f':
            parseLiteral("false");
            return {false};
        case 'n':
            parseLiteral("null");
            return {nullptr};
        default:
            return {parseNumber()};
        }
    }

    JsonValue::Object parseObject(std::size_t depth) {
        expect('{');
        JsonValue::Object object;
        if (consume('}')) {
            return object;
        }
        while (true) {
            skipWhitespace();
            if (position_ == input_.size() || input_[position_] != '"') {
                fail("expected an object key");
            }
            std::string key = parseString();
            expect(':');
            JsonValue value = parseValue(depth);
            if (!object.emplace(std::move(key), std::move(value)).second) {
                fail("duplicate object key");
            }
            if (consume('}')) {
                return object;
            }
            expect(',');
        }
    }

    JsonValue::Array parseArray(std::size_t depth) {
        expect('[');
        JsonValue::Array array;
        if (consume(']')) {
            return array;
        }
        while (true) {
            array.push_back(parseValue(depth));
            if (consume(']')) {
                return array;
            }
            expect(',');
        }
    }

    std::uint32_t parseHexCodeUnit() {
        if (position_ + 4 > input_.size()) {
            fail("incomplete Unicode escape");
        }
        std::uint32_t result = 0;
        for (std::size_t index = 0; index < 4; ++index) {
            const char character = input_[position_++];
            result <<= 4;
            if (character >= '0' && character <= '9') {
                result |= static_cast<std::uint32_t>(character - '0');
            } else if (character >= 'a' && character <= 'f') {
                result |= static_cast<std::uint32_t>(character - 'a' + 10);
            } else if (character >= 'A' && character <= 'F') {
                result |= static_cast<std::uint32_t>(character - 'A' + 10);
            } else {
                fail("invalid Unicode escape");
            }
        }
        return result;
    }

    static void appendUtf8(std::string& output, std::uint32_t codePoint) {
        if (codePoint <= 0x7f) {
            output.push_back(static_cast<char>(codePoint));
        } else if (codePoint <= 0x7ff) {
            output.push_back(static_cast<char>(0xc0 | (codePoint >> 6)));
            output.push_back(static_cast<char>(0x80 | (codePoint & 0x3f)));
        } else if (codePoint <= 0xffff) {
            output.push_back(static_cast<char>(0xe0 | (codePoint >> 12)));
            output.push_back(static_cast<char>(0x80 | ((codePoint >> 6) & 0x3f)));
            output.push_back(static_cast<char>(0x80 | (codePoint & 0x3f)));
        } else {
            output.push_back(static_cast<char>(0xf0 | (codePoint >> 18)));
            output.push_back(static_cast<char>(0x80 | ((codePoint >> 12) & 0x3f)));
            output.push_back(static_cast<char>(0x80 | ((codePoint >> 6) & 0x3f)));
            output.push_back(static_cast<char>(0x80 | (codePoint & 0x3f)));
        }
    }

    std::string parseString() {
        expect('"');
        std::string result;
        while (position_ < input_.size()) {
            const unsigned char character = static_cast<unsigned char>(input_[position_++]);
            if (character == '"') {
                return result;
            }
            if (character < 0x20) {
                fail("unescaped control character in string");
            }
            if (character != '\\') {
                result.push_back(static_cast<char>(character));
                continue;
            }
            if (position_ == input_.size()) {
                fail("incomplete escape sequence");
            }
            switch (input_[position_++]) {
            case '"':
                result.push_back('"');
                break;
            case '\\':
                result.push_back('\\');
                break;
            case '/':
                result.push_back('/');
                break;
            case 'b':
                result.push_back('\b');
                break;
            case 'f':
                result.push_back('\f');
                break;
            case 'n':
                result.push_back('\n');
                break;
            case 'r':
                result.push_back('\r');
                break;
            case 't':
                result.push_back('\t');
                break;
            case 'u': {
                std::uint32_t codePoint = parseHexCodeUnit();
                if (codePoint >= 0xd800 && codePoint <= 0xdbff) {
                    if (position_ + 2 > input_.size() || input_[position_] != '\\' ||
                        input_[position_ + 1] != 'u') {
                        fail("high surrogate is missing its low surrogate");
                    }
                    position_ += 2;
                    const std::uint32_t low = parseHexCodeUnit();
                    if (low < 0xdc00 || low > 0xdfff) {
                        fail("invalid low surrogate");
                    }
                    codePoint = 0x10000 + ((codePoint - 0xd800) << 10) + (low - 0xdc00);
                } else if (codePoint >= 0xdc00 && codePoint <= 0xdfff) {
                    fail("unexpected low surrogate");
                }
                appendUtf8(result, codePoint);
                break;
            }
            default:
                fail("unknown escape sequence");
            }
        }
        fail("unterminated string");
    }

    double parseNumber() {
        const std::size_t start = position_;
        if (position_ < input_.size() && input_[position_] == '-') {
            ++position_;
        }
        if (position_ == input_.size()) {
            fail("incomplete number");
        }
        if (input_[position_] == '0') {
            ++position_;
            if (position_ < input_.size() && input_[position_] >= '0' && input_[position_] <= '9') {
                fail("leading zero in number");
            }
        } else if (input_[position_] >= '1' && input_[position_] <= '9') {
            while (position_ < input_.size() && input_[position_] >= '0' &&
                   input_[position_] <= '9') {
                ++position_;
            }
        } else {
            fail("invalid number");
        }
        if (position_ < input_.size() && input_[position_] == '.') {
            ++position_;
            const std::size_t fractionStart = position_;
            while (position_ < input_.size() && input_[position_] >= '0' &&
                   input_[position_] <= '9') {
                ++position_;
            }
            if (fractionStart == position_) {
                fail("missing fraction digits");
            }
        }
        if (position_ < input_.size() && (input_[position_] == 'e' || input_[position_] == 'E')) {
            ++position_;
            if (position_ < input_.size() &&
                (input_[position_] == '+' || input_[position_] == '-')) {
                ++position_;
            }
            const std::size_t exponentStart = position_;
            while (position_ < input_.size() && input_[position_] >= '0' &&
                   input_[position_] <= '9') {
                ++position_;
            }
            if (exponentStart == position_) {
                fail("missing exponent digits");
            }
        }
        double result = 0.0;
        const auto [end, error] =
            std::from_chars(input_.data() + start, input_.data() + position_, result);
        if (error != std::errc{} || end != input_.data() + position_ || !std::isfinite(result)) {
            fail("number is out of range");
        }
        return result;
    }

    void parseLiteral(std::string_view literal) {
        if (input_.substr(position_, literal.size()) != literal) {
            fail("invalid literal");
        }
        position_ += literal.size();
    }

    std::string_view input_;
    std::size_t position_ = 0;
};

const JsonValue::Object& asObject(const JsonValue& value, const char* context) {
    const auto* object = std::get_if<JsonValue::Object>(&value.value);
    if (object == nullptr) {
        throw std::runtime_error(std::string("Bus override ") + context + " must be an object");
    }
    return *object;
}

const JsonValue::Array& asArray(const JsonValue& value, const char* context) {
    const auto* array = std::get_if<JsonValue::Array>(&value.value);
    if (array == nullptr) {
        throw std::runtime_error(std::string("Bus override ") + context + " must be an array");
    }
    return *array;
}

const JsonValue& required(const JsonValue::Object& object, const char* key, const char* context) {
    const auto found = object.find(key);
    if (found == object.end()) {
        throw std::runtime_error(std::string("Bus override ") + context + " is missing field " +
                                 key);
    }
    return found->second;
}

std::string asString(const JsonValue& value, const char* context) {
    const auto* text = std::get_if<std::string>(&value.value);
    if (text == nullptr) {
        throw std::runtime_error(std::string("Bus override ") + context + " must be a string");
    }
    return *text;
}

double asNumber(const JsonValue& value, const char* context) {
    const auto* number = std::get_if<double>(&value.value);
    if (number == nullptr || !std::isfinite(*number)) {
        throw std::runtime_error(std::string("Bus override ") + context +
                                 " must be a finite number");
    }
    return *number;
}

bool asBool(const JsonValue& value, const char* context) {
    const auto* boolean = std::get_if<bool>(&value.value);
    if (boolean == nullptr) {
        throw std::runtime_error(std::string("Bus override ") + context + " must be a boolean");
    }
    return *boolean;
}

std::array<double, 3> asVector3(const JsonValue& value, const char* context) {
    const JsonValue::Array& array = asArray(value, context);
    if (array.size() != 3) {
        throw std::runtime_error(std::string("Bus override ") + context +
                                 " must contain exactly three numbers");
    }
    return {asNumber(array[0], context), asNumber(array[1], context), asNumber(array[2], context)};
}

std::optional<double> asOptionalNumber(const JsonValue& value, const char* context) {
    if (std::holds_alternative<std::nullptr_t>(value.value)) {
        return std::nullopt;
    }
    return asNumber(value, context);
}

void writeString(std::ostream& output, std::string_view value) {
    output << '"';
    for (const unsigned char character : value) {
        switch (character) {
        case '"':
            output << "\\\"";
            break;
        case '\\':
            output << "\\\\";
            break;
        case '\b':
            output << "\\b";
            break;
        case '\f':
            output << "\\f";
            break;
        case '\n':
            output << "\\n";
            break;
        case '\r':
            output << "\\r";
            break;
        case '\t':
            output << "\\t";
            break;
        default:
            if (character < 0x20) {
                constexpr char digits[] = "0123456789abcdef";
                output << "\\u00" << digits[character >> 4] << digits[character & 0x0f];
            } else {
                output << static_cast<char>(character);
            }
        }
    }
    output << '"';
}

void writeNumber(std::ostream& output, double value) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument("Bus override numbers must be finite");
    }
    output << std::setprecision(std::numeric_limits<double>::max_digits10) << value;
}

void writeVector3(std::ostream& output, const std::array<double, 3>& value) {
    output << '[';
    writeNumber(output, value[0]);
    output << ',';
    writeNumber(output, value[1]);
    output << ',';
    writeNumber(output, value[2]);
    output << ']';
}

void writeOptionalNumber(std::ostream& output, const std::optional<double>& value) {
    if (value) {
        writeNumber(output, *value);
    } else {
        output << "null";
    }
}

std::string normalizedPathKey(const std::filesystem::path& path) {
    std::string key = std::filesystem::absolute(path).lexically_normal().generic_string();
#ifdef _WIN32
    std::transform(key.begin(), key.end(), key.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
#endif
    return key;
}

std::string scopeName(BusOverrideScope scope) {
    switch (scope) {
    case BusOverrideScope::Model:
        return "model";
    case BusOverrideScope::BusConfiguration:
        return "bus-configuration";
    case BusOverrideScope::Appearance:
        return "appearance";
    }
    throw std::invalid_argument("Invalid bus override scope");
}

BusOverrideScope parseScope(const std::string& value) {
    if (value == "model") {
        return BusOverrideScope::Model;
    }
    if (value == "bus-configuration") {
        return BusOverrideScope::BusConfiguration;
    }
    if (value == "appearance") {
        return BusOverrideScope::Appearance;
    }
    throw std::runtime_error("Unknown bus override scope: " + value);
}

void validateRange(double value, double maximumMagnitude, const char* context) {
    if (!std::isfinite(value) || std::abs(value) > maximumMagnitude) {
        throw std::runtime_error(std::string("Bus override ") + context + " is out of range");
    }
}

void validatePose(const BusLightPoseOverride& pose) {
    for (double value : pose.positionOffset) {
        validateRange(value, 1000.0, "light position offset");
    }
    for (double value : pose.rotationDegrees) {
        validateRange(value, 36000.0, "light rotation");
    }
}

void validateCamera(const BusCameraOverride& camera) {
    for (double value : camera.positionOffset) {
        validateRange(value, 1000.0, "camera position offset");
    }
    validateRange(camera.panOffsetDegrees, 36000.0, "camera pan");
    validateRange(camera.tiltOffsetDegrees, 36000.0, "camera tilt");
    validateRange(camera.orbitDistanceOffset, 1000.0, "camera orbit distance");
    if (camera.fieldOfView && (!std::isfinite(*camera.fieldOfView) || *camera.fieldOfView < 1.0 ||
                               *camera.fieldOfView > 179.0)) {
        throw std::runtime_error("Bus override camera field of view must be between 1 and 179");
    }
}

void validateRecord(const BusOverrideRecord& record) {
    if (record.targetKey.empty()) {
        throw std::runtime_error("Bus override target key must not be empty");
    }
    for (const auto& [id, pose] : record.lights) {
        if (id.empty()) {
            throw std::runtime_error("Bus override light ID must not be empty");
        }
        validatePose(pose);
    }
    std::unordered_set<std::string> copyIds;
    for (const BusLightCopyOverride& copy : record.copies) {
        if (copy.id.empty() || copy.sourceId.empty() || record.lights.contains(copy.id) ||
            !copyIds.insert(copy.id).second) {
            throw std::runtime_error("Bus override copy IDs and source IDs must be unique and set");
        }
        if (!record.lights.contains(copy.sourceId)) {
            throw std::runtime_error("Bus override copies must refer to a base light override");
        }
        validatePose(copy.pose);
    }
    for (const auto& [id, camera] : record.cameras) {
        if (id.empty()) {
            throw std::runtime_error("Bus override camera ID must not be empty");
        }
        validateCamera(camera);
    }
    const auto& fov = record.fieldOfView;
    for (const auto& value : {fov.defaultDegrees, fov.minimumDegrees, fov.maximumDegrees}) {
        if (value && (!std::isfinite(*value) || *value < 1.0 || *value > 179.0)) {
            throw std::runtime_error("Bus override FOV values must be between 1 and 179");
        }
    }
    if (fov.minimumDegrees && fov.maximumDegrees && *fov.minimumDegrees > *fov.maximumDegrees) {
        throw std::runtime_error("Bus override minimum FOV exceeds maximum FOV");
    }
    if (fov.defaultDegrees && fov.minimumDegrees && *fov.defaultDegrees < *fov.minimumDegrees) {
        throw std::runtime_error("Bus override default FOV is below the minimum");
    }
    if (fov.defaultDegrees && fov.maximumDegrees && *fov.defaultDegrees > *fov.maximumDegrees) {
        throw std::runtime_error("Bus override default FOV exceeds the maximum");
    }
}

BusLightPoseOverride readLightPose(const JsonValue& value, const char* context) {
    const JsonValue::Object& object = asObject(value, context);
    BusLightPoseOverride pose;
    pose.enabled = asBool(required(object, "enabled", context), context);
    pose.positionOffset = asVector3(required(object, "positionOffset", context), context);
    pose.rotationDegrees = asVector3(required(object, "rotationDegrees", context), context);
    validatePose(pose);
    return pose;
}

BusCameraOverride readCamera(const JsonValue& value) {
    constexpr const char* context = "camera override";
    const JsonValue::Object& object = asObject(value, context);
    BusCameraOverride camera;
    camera.positionOffset = asVector3(required(object, "positionOffset", context), context);
    camera.panOffsetDegrees = asNumber(required(object, "panOffsetDegrees", context), context);
    camera.tiltOffsetDegrees = asNumber(required(object, "tiltOffsetDegrees", context), context);
    camera.orbitDistanceOffset =
        asNumber(required(object, "orbitDistanceOffset", context), context);
    camera.fieldOfView = asOptionalNumber(required(object, "fieldOfView", context), context);
    validateCamera(camera);
    return camera;
}

BusOverrideRecord readRecord(const JsonValue& value) {
    constexpr const char* context = "record";
    const JsonValue::Object& object = asObject(value, context);
    BusOverrideRecord record;
    record.scope = parseScope(asString(required(object, "scope", context), context));
    record.targetKey = asString(required(object, "targetKey", context), context);
    const JsonValue::Object& lights = asObject(required(object, "lights", context), "lights");
    for (const auto& [id, item] : lights) {
        record.lights.emplace(id, readLightPose(item, "light override"));
    }
    const JsonValue::Array& copies = asArray(required(object, "copies", context), "copies");
    for (const JsonValue& valueCopy : copies) {
        const JsonValue::Object& copyObject = asObject(valueCopy, "light copy");
        BusLightCopyOverride copy;
        copy.id = asString(required(copyObject, "id", "light copy"), "light copy ID");
        copy.sourceId =
            asString(required(copyObject, "sourceId", "light copy"), "light copy source ID");
        copy.pose = readLightPose(required(copyObject, "pose", "light copy"), "light copy pose");
        record.copies.push_back(std::move(copy));
    }
    const JsonValue::Object& cameras = asObject(required(object, "cameras", context), "cameras");
    for (const auto& [id, item] : cameras) {
        record.cameras.emplace(id, readCamera(item));
    }
    const JsonValue::Object& fov =
        asObject(required(object, "fieldOfView", context), "field of view");
    record.fieldOfView.defaultDegrees =
        asOptionalNumber(required(fov, "default", "field of view"), "field of view default");
    record.fieldOfView.minimumDegrees =
        asOptionalNumber(required(fov, "minimum", "field of view"), "field of view minimum");
    record.fieldOfView.maximumDegrees =
        asOptionalNumber(required(fov, "maximum", "field of view"), "field of view maximum");
    validateRecord(record);
    return record;
}

void writeLightPose(std::ostream& output, const BusLightPoseOverride& pose) {
    output << "{\"enabled\":" << (pose.enabled ? "true" : "false") << ",\"positionOffset\":";
    writeVector3(output, pose.positionOffset);
    output << ",\"rotationDegrees\":";
    writeVector3(output, pose.rotationDegrees);
    output << '}';
}

void writeRecord(std::ostream& output, const BusOverrideRecord& record) {
    validateRecord(record);
    output << "{\"scope\":";
    writeString(output, scopeName(record.scope));
    output << ",\"targetKey\":";
    writeString(output, record.targetKey);
    output << ",\"lights\":{";
    std::vector<std::string> lightIds;
    lightIds.reserve(record.lights.size());
    for (const auto& [id, pose] : record.lights) {
        static_cast<void>(pose);
        lightIds.push_back(id);
    }
    std::sort(lightIds.begin(), lightIds.end());
    for (std::size_t index = 0; index < lightIds.size(); ++index) {
        if (index != 0) {
            output << ',';
        }
        writeString(output, lightIds[index]);
        output << ':';
        writeLightPose(output, record.lights.at(lightIds[index]));
    }
    output << "},\"copies\":[";
    std::vector<const BusLightCopyOverride*> copies;
    copies.reserve(record.copies.size());
    for (const BusLightCopyOverride& copy : record.copies) {
        copies.push_back(&copy);
    }
    std::sort(copies.begin(), copies.end(),
              [](const auto* first, const auto* second) { return first->id < second->id; });
    for (std::size_t index = 0; index < copies.size(); ++index) {
        if (index != 0) {
            output << ',';
        }
        const BusLightCopyOverride& copy = *copies[index];
        output << "{\"id\":";
        writeString(output, copy.id);
        output << ",\"sourceId\":";
        writeString(output, copy.sourceId);
        output << ",\"pose\":";
        writeLightPose(output, copy.pose);
        output << '}';
    }
    output << "],\"cameras\":{";
    std::vector<std::string> cameraIds;
    cameraIds.reserve(record.cameras.size());
    for (const auto& [id, camera] : record.cameras) {
        static_cast<void>(camera);
        cameraIds.push_back(id);
    }
    std::sort(cameraIds.begin(), cameraIds.end());
    for (std::size_t index = 0; index < cameraIds.size(); ++index) {
        if (index != 0) {
            output << ',';
        }
        const BusCameraOverride& camera = record.cameras.at(cameraIds[index]);
        writeString(output, cameraIds[index]);
        output << ":{\"positionOffset\":";
        writeVector3(output, camera.positionOffset);
        output << ",\"panOffsetDegrees\":";
        writeNumber(output, camera.panOffsetDegrees);
        output << ",\"tiltOffsetDegrees\":";
        writeNumber(output, camera.tiltOffsetDegrees);
        output << ",\"orbitDistanceOffset\":";
        writeNumber(output, camera.orbitDistanceOffset);
        output << ",\"fieldOfView\":";
        writeOptionalNumber(output, camera.fieldOfView);
        output << '}';
    }
    output << "},\"fieldOfView\":{\"default\":";
    writeOptionalNumber(output, record.fieldOfView.defaultDegrees);
    output << ",\"minimum\":";
    writeOptionalNumber(output, record.fieldOfView.minimumDegrees);
    output << ",\"maximum\":";
    writeOptionalNumber(output, record.fieldOfView.maximumDegrees);
    output << "}}";
}

} // namespace

std::filesystem::path busOverridesPreferencesPath() {
#ifdef _WIN32
    const char* base = std::getenv("APPDATA");
    if (base == nullptr || *base == '\0') {
        throw std::runtime_error("APPDATA is not set; cannot locate Bus Overrides settings");
    }
    return std::filesystem::path(base) / "OpenBus" / "bus_overrides.json";
#else
    if (const char* config = std::getenv("XDG_CONFIG_HOME"); config != nullptr && *config != '\0') {
        return std::filesystem::path(config) / "OpenBus" / "bus_overrides.json";
    }
    const char* home = std::getenv("HOME");
    if (home == nullptr || *home == '\0') {
        throw std::runtime_error("HOME is not set; cannot locate Bus Overrides settings");
    }
    return std::filesystem::path(home) / ".config" / "OpenBus" / "bus_overrides.json";
#endif
}

std::string busOverridePathKey(const std::filesystem::path& path) {
    return normalizedPathKey(path);
}

BusOverrides loadBusOverrides(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        if (!std::filesystem::exists(path)) {
            return {};
        }
        throw std::runtime_error("Unable to open Bus Overrides file: " + path.string());
    }
    const std::string contents((std::istreambuf_iterator<char>(input)),
                               std::istreambuf_iterator<char>());
    if (input.bad()) {
        throw std::runtime_error("Failed while reading Bus Overrides file: " + path.string());
    }
    const JsonValue root = JsonParser(contents).parse();
    const JsonValue::Object& object = asObject(root, "root");
    if (asNumber(required(object, "version", "root"), "version") != 1.0) {
        throw std::runtime_error("Unsupported Bus Overrides file version");
    }
    BusOverrides result;
    const JsonValue::Array& records = asArray(required(object, "records", "root"), "records");
    std::unordered_set<std::string> recordKeys;
    for (const JsonValue& value : records) {
        BusOverrideRecord record = readRecord(value);
        const std::string uniqueKey = scopeName(record.scope) + "\n" + record.targetKey;
        if (!recordKeys.insert(uniqueKey).second) {
            throw std::runtime_error("Duplicate Bus Overrides scope and target record");
        }
        result.records.push_back(std::move(record));
    }
    return result;
}

void saveBusOverrides(const std::filesystem::path& path, const BusOverrides& overrides) {
    const std::filesystem::path parent = path.parent_path();
    if (!parent.empty()) {
        std::filesystem::create_directories(parent);
    }
    std::unordered_set<std::string> recordKeys;
    for (const BusOverrideRecord& record : overrides.records) {
        validateRecord(record);
        if (!recordKeys.insert(scopeName(record.scope) + "\n" + record.targetKey).second) {
            throw std::invalid_argument("Duplicate Bus Overrides scope and target record");
        }
    }
    openbus::core::writeFileAtomically(path, [&](std::ostream& output) {
        output << "{\"version\":1,\"records\":[";
        std::vector<const BusOverrideRecord*> records;
        records.reserve(overrides.records.size());
        for (const BusOverrideRecord& record : overrides.records) {
            records.push_back(&record);
        }
        std::sort(records.begin(), records.end(), [](const auto* first, const auto* second) {
            const std::string firstScope = scopeName(first->scope);
            const std::string secondScope = scopeName(second->scope);
            return firstScope == secondScope ? first->targetKey < second->targetKey
                                             : firstScope < secondScope;
        });
        for (std::size_t index = 0; index < records.size(); ++index) {
            if (index != 0) {
                output << ',';
            }
            writeRecord(output, *records[index]);
        }
        output << "]}\n";
    });
}

std::string busOverrideScopeName(BusOverrideScope scope) {
    switch (scope) {
    case BusOverrideScope::Model:
        return "Model";
    case BusOverrideScope::BusConfiguration:
        return "Bus configuration";
    case BusOverrideScope::Appearance:
        return "Appearance";
    }
    throw std::invalid_argument("Invalid bus override scope");
}

std::string busOverrideTargetKey(BusOverrideScope scope, const BusOverrideIdentity& identity) {
    switch (scope) {
    case BusOverrideScope::Model:
        return identity.modelKey;
    case BusOverrideScope::BusConfiguration:
        return identity.busConfigurationKey;
    case BusOverrideScope::Appearance:
        if (identity.busConfigurationKey.empty() || identity.appearanceKey.empty()) {
            return {};
        }
        return identity.busConfigurationKey + "|" + identity.appearanceKey;
    }
    throw std::invalid_argument("Invalid bus override scope");
}

const BusOverrideRecord* findBusOverride(const BusOverrides& overrides,
                                         const BusOverrideIdentity& identity) {
    constexpr std::array<BusOverrideScope, 3> precedence = {
        BusOverrideScope::Appearance, BusOverrideScope::BusConfiguration, BusOverrideScope::Model};
    for (const BusOverrideScope scope : precedence) {
        const std::string targetKey = busOverrideTargetKey(scope, identity);
        if (targetKey.empty()) {
            continue;
        }
        const auto found =
            std::find_if(overrides.records.begin(), overrides.records.end(),
                         [&](const BusOverrideRecord& record) {
                             return record.scope == scope && record.targetKey == targetKey;
                         });
        if (found != overrides.records.end()) {
            return &*found;
        }
    }
    return nullptr;
}

BusOverrideRecord& getOrCreateBusOverride(BusOverrides& overrides, BusOverrideScope scope,
                                          const BusOverrideIdentity& identity) {
    const std::string targetKey = busOverrideTargetKey(scope, identity);
    if (targetKey.empty()) {
        throw std::invalid_argument("Cannot create a Bus Override with an empty target key");
    }
    const auto found = std::find_if(
        overrides.records.begin(), overrides.records.end(), [&](const BusOverrideRecord& record) {
            return record.scope == scope && record.targetKey == targetKey;
        });
    if (found != overrides.records.end()) {
        return *found;
    }
    BusOverrideRecord record;
    record.scope = scope;
    record.targetKey = targetKey;
    overrides.records.push_back(std::move(record));
    return overrides.records.back();
}

std::string busOverrideCameraId(const VehicleCamera& camera, std::size_t cameraIndex,
                                const std::vector<VehicleCamera>& cameras) {
    const char* kind = nullptr;
    switch (camera.kind) {
    case VehicleCameraKind::Driver:
        kind = "driver";
        break;
    case VehicleCameraKind::Passenger:
        kind = "passenger";
        break;
    case VehicleCameraKind::Reflexion:
        kind = "mirror";
        break;
    case VehicleCameraKind::Reflexion2:
        kind = "mirror2";
        break;
    }
    std::size_t ordinal = 0;
    for (std::size_t index = 0; index < std::min(cameraIndex, cameras.size()); ++index) {
        if (cameras[index].kind == camera.kind) {
            ++ordinal;
        }
    }
    std::string id;
    id.append(kind == nullptr ? "camera" : kind);
    id.push_back(':');
    id.append(std::to_string(ordinal));
    return id;
}

std::string busOverrideLightId(std::string_view kind, std::size_t index) {
    return std::string(kind) + ":" + std::to_string(index);
}

void applyBusLightPoseOverride(ModelInteriorLight& light, const BusLightPoseOverride& override) {
    for (std::size_t axis = 0; axis < light.position.size(); ++axis) {
        light.position[axis] += override.positionOffset[axis];
    }
}

namespace {

std::array<double, 3> rotateOmsiDirection(const std::array<double, 3>& rawDirection,
                                          const std::array<double, 3>& rotationDegrees) {
    constexpr double degreesToRadians = 3.14159265358979323846 / 180.0;
    const double roll = rotationDegrees[0] * degreesToRadians;
    const double pitch = rotationDegrees[1] * degreesToRadians;
    const double yaw = rotationDegrees[2] * degreesToRadians;
    std::array<double, 3> vector = {rawDirection[1], -rawDirection[0], rawDirection[2]};
    const double cosRoll = std::cos(roll);
    const double sinRoll = std::sin(roll);
    vector = {vector[0], cosRoll * vector[1] - sinRoll * vector[2],
              sinRoll * vector[1] + cosRoll * vector[2]};
    const double cosPitch = std::cos(pitch);
    const double sinPitch = std::sin(pitch);
    vector = {cosPitch * vector[0] + sinPitch * vector[2], vector[1],
              -sinPitch * vector[0] + cosPitch * vector[2]};
    const double cosYaw = std::cos(yaw);
    const double sinYaw = std::sin(yaw);
    vector = {cosYaw * vector[0] - sinYaw * vector[1], sinYaw * vector[0] + cosYaw * vector[1],
              vector[2]};
    return {-vector[1], vector[0], vector[2]};
}

void applyRotation(std::vector<double>& parameters, std::size_t firstIndex,
                   const std::array<double, 3>& rotationDegrees) {
    if (parameters.size() < firstIndex + 3) {
        return;
    }
    const auto rotated = rotateOmsiDirection(
        {parameters[firstIndex], parameters[firstIndex + 1], parameters[firstIndex + 2]},
        rotationDegrees);
    std::copy(rotated.begin(), rotated.end(),
              parameters.begin() + static_cast<std::ptrdiff_t>(firstIndex));
}

void applyRotation(std::array<double, 12>& parameters, std::size_t firstIndex,
                   const std::array<double, 3>& rotationDegrees) {
    const auto rotated = rotateOmsiDirection(
        {parameters[firstIndex], parameters[firstIndex + 1], parameters[firstIndex + 2]},
        rotationDegrees);
    std::copy(rotated.begin(), rotated.end(),
              parameters.begin() + static_cast<std::ptrdiff_t>(firstIndex));
}

} // namespace

void applyBusLightPoseOverride(ModelEnhancedLight& light, const BusLightPoseOverride& override) {
    if (light.parameters.size() >= 3) {
        for (std::size_t axis = 0; axis < override.positionOffset.size(); ++axis) {
            light.parameters[axis] += override.positionOffset[axis];
        }
    }
    if (light.enhanced) {
        applyRotation(light.parameters, 3, override.rotationDegrees);
        applyRotation(light.parameters, 6, override.rotationDegrees);
    }
}

void applyBusLightPoseOverride(ModelSpotlight& light, const BusLightPoseOverride& override) {
    for (std::size_t axis = 0; axis < override.positionOffset.size(); ++axis) {
        light.parameters[axis] += override.positionOffset[axis];
    }
    applyRotation(light.parameters, 3, override.rotationDegrees);
}

} // namespace openbus::app
