#include "ProbeTempDirectory.h"
#include "core/AtomicFile.h"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

std::string readText(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    require(static_cast<bool>(input), "Could not read the atomically written file");
    return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

bool hasTemporaryFile(const std::filesystem::path& root, const std::string& destinationName) {
    const std::string prefix = destinationName + ".tmp-";
    for (const auto& entry : std::filesystem::directory_iterator(root)) {
        if (entry.path().filename().string().starts_with(prefix)) {
            return true;
        }
    }
    return false;
}

void writeText(const std::filesystem::path& path, const std::string& value) {
    openbus::core::writeFileAtomically(path, [&](std::ostream& output) { output << value; });
}

void checkCommitAndReplacement(const std::filesystem::path& root) {
    const auto path = root / "preferences.txt";
    writeText(path, "first value");
    require(readText(path) == "first value", "The first atomic write was incomplete");

    writeText(path, "replacement value");
    require(readText(path) == "replacement value",
            "Replacing an existing destination did not commit the new data");
    require(!hasTemporaryFile(root, path.filename().string()),
            "A successful atomic write left its temporary file behind");
}

void checkCallbackFailurePreservesDestination(const std::filesystem::path& root) {
    const auto path = root / "preferences.txt";
    bool callbackFailureReported = false;
    try {
        openbus::core::writeFileAtomically(path, [](std::ostream& output) {
            output << "partial value";
            throw std::runtime_error("intentional writer failure");
        });
    } catch (const std::runtime_error& error) {
        callbackFailureReported =
            std::string(error.what()) == "intentional writer failure";
    }

    require(callbackFailureReported, "The writer callback failure was not propagated");
    require(readText(path) == "replacement value",
            "A failed atomic write changed the previous destination");
    require(!hasTemporaryFile(root, path.filename().string()),
            "A failed atomic write left its temporary file behind");
}

void checkUnwritableDestination(const std::filesystem::path& root) {
    const auto path = root / "missing-directory" / "file.txt";
    bool writeFailureReported = false;
    try {
        writeText(path, "unreachable");
    } catch (const std::runtime_error&) {
        writeFailureReported = true;
    }
    require(writeFailureReported, "An invalid destination was accepted");
}

} // namespace

int main() {
    const auto root = openbus::probe::makeProbeDirectory("openbus_atomic_file_probe", false);
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup() { openbus::probe::removeProbeDirectory(path); }
    } cleanup{root};

    try {
        checkCommitAndReplacement(root);
        checkCallbackFailurePreservesDestination(root);
        checkUnwritableDestination(root);
    } catch (const std::exception& error) {
        std::cerr << "Atomic file probe failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
