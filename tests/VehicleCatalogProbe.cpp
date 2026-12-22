#include "config/VehicleCatalog.h"
#include "config/HofData.h"
#include "core/Utf8Path.h"
#include "ProbeTempDirectory.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

int main() try {
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("openbus_vehicle_catalog_probe");
    const std::filesystem::path vehiclesDirectory = root / "Vehicles";
    const std::filesystem::path busDirectory = vehiclesDirectory / "Example" / "CityBus";
    const std::filesystem::path textureDirectory = busDirectory / "Texture" / "Paints";
    std::filesystem::create_directories(textureDirectory);

    const std::filesystem::path busPath = busDirectory / "city.bus";
    std::ofstream bus(busPath);
    bus << "[friendlyname]\nExample Motors\nCity Bus\nDefault Paint\n[model]\nmodel.cfg\n";
    bus.close();
    std::ofstream alternativeTexture(textureDirectory / "red.dds");
    alternativeTexture << "texture";
    alternativeTexture.close();
    std::ofstream defaultTexture(textureDirectory / "default.dds");
    defaultTexture << "texture";
    defaultTexture.close();

    const std::filesystem::path ctiPath = textureDirectory / "paint.cti";
    std::ofstream cti(ctiPath);
    cti << "[item]\nDefault Paint\nBody\ndefault.dds\n"
           "[setvar]\nvis_default_paint\n1\n"
           "[item]\nRed Livery\nBody\nred.dds\n"
           "[item]\nRed Livery\nInterior\nred.dds\n"
           "[setvar]\nvis_red_livery\n0.5\n";
    cti.close();

    const std::filesystem::path parentTexturePath = busDirectory.parent_path() / "blue.dds";
    std::ofstream parentTexture(parentTexturePath);
    parentTexture << "texture";
    parentTexture.close();
    const std::filesystem::path parentCtiPath = busDirectory.parent_path() / "paint.cti";
    std::ofstream parentCti(parentCtiPath);
    parentCti << "[item]\nBlue Livery\nBody\nblue.dds\n";
    parentCti.close();

    const std::filesystem::path hofPath = busDirectory.parent_path() / "Example Depot.hof";
    std::ofstream hof(hofPath);
    hof << "[name]\nExample Depot\n"
           "[infosystem_trip]\n1001\nOutbound\n0\n100\n"
           "[infosystem_busstop_list]\n2\nSTOP_A\nSTOP_B\n";
    hof.close();
    const std::filesystem::path otherBusDirectory = vehiclesDirectory / "OtherBus";
    std::filesystem::create_directories(otherBusDirectory);
    const std::filesystem::path otherHofPath = otherBusDirectory / "Other Depot.hof";
    std::ofstream otherHof(otherHofPath);
    otherHof << "[name]\nOther Depot\n";
    otherHof.close();

    const std::vector<openbus::config::VehicleCatalogEntry> vehicles =
        openbus::config::discoverVehicleCatalog(vehiclesDirectory);
    const std::vector<openbus::config::VehicleAppearance> appearances =
        openbus::config::discoverVehicleAppearances(busPath, vehiclesDirectory);
#ifdef _WIN32
    const std::vector<openbus::config::VehicleAppearance> differentlyCasedAppearances =
        openbus::config::discoverVehicleAppearances(busPath, root / "vehicles");
#endif
    const std::vector<openbus::config::VehicleDepot> depots =
        openbus::config::discoverVehicleDepots(busPath, vehiclesDirectory);
    const std::vector<openbus::config::VehicleDepot> allDepots =
        openbus::config::discoverAllVehicleDepots(vehiclesDirectory);
    const openbus::config::HofData parsedHof = openbus::config::loadHofData(hofPath);
    const auto utf16HofPath = root / "utf16.hof";
    {
        std::ofstream utf16(utf16HofPath, std::ios::binary);
        utf16.put(static_cast<char>(0xff));
        utf16.put(static_cast<char>(0xfe));
        for (const char character : std::string("[global_strings]\n3\nFirst\n\nThird\n")) {
            utf16.put(character);
            utf16.put('\0');
        }
    }
    const auto utf16Hof = openbus::config::loadHofData(utf16HofPath);
    const auto redAppearance =
        std::find_if(appearances.begin(), appearances.end(),
                     [](const openbus::config::VehicleAppearance& appearance) {
                         return appearance.name == "Red Livery";
                     });
    const auto blueAppearance =
        std::find_if(appearances.begin(), appearances.end(),
                     [](const openbus::config::VehicleAppearance& appearance) {
                         return appearance.name == "Blue Livery";
                     });
    const auto* defaultAppearance =
        openbus::config::findVehicleAppearance(appearances, "default paint");
    const std::filesystem::path invalidCtiPath = textureDirectory / "invalid.cti";
    std::ofstream invalidCti(invalidCtiPath);
    invalidCti << "[item]\nInvalid Paint\nBody\ndefault.dds\n"
                  "[setvar]\ninvalid_repaint_variable\nnot-a-number\n";
    invalidCti.close();
    bool invalidSetvarRejected = false;
    try {
        (void)openbus::config::discoverVehicleAppearances(busPath, vehiclesDirectory);
    } catch (const std::runtime_error&) {
        invalidSetvarRejected = true;
    }
    const std::filesystem::path ctcDirectory = busDirectory / "Texture" / "Repaints" / "Body";
    std::filesystem::create_directories(ctcDirectory);
    std::ofstream ctcTexture(ctcDirectory / "scoped.dds");
    ctcTexture << "texture";
    ctcTexture.close();
    const std::filesystem::path ctcPath = ctcDirectory / "repaint.cti";
    std::ofstream ctc(ctcPath);
    ctc << "[item]\nCTC Repaint\nBody\nscoped.dds\n";
    ctc.close();
    const std::vector<ModelCtcTemplate> ctcTemplates = {{"Body", "Texture\\Repaints\\Body", 0}};
    const std::vector<openbus::config::VehicleAppearance> ctcAppearances =
        openbus::config::discoverVehicleAppearances(busPath, vehiclesDirectory, ctcTemplates);
    const std::string unicodeDirectoryUtf8 = "B\xC3\xB6rzs\xC3\xB6ny";
#ifdef _WIN32
    const std::string encodedDirectoryName = "B\xF6rzs\xF6ny";
#else
    const std::string encodedDirectoryName = unicodeDirectoryUtf8;
#endif
    const std::filesystem::path unicodeCtcDirectory =
        busDirectory / "Texture" / openbus::pathFromUtf8(unicodeDirectoryUtf8);
    std::filesystem::create_directories(unicodeCtcDirectory);
    const std::filesystem::path unicodeTexturePath =
        unicodeCtcDirectory / openbus::pathFromUtf8(unicodeDirectoryUtf8 + ".dds");
    std::ofstream unicodeTexture(unicodeTexturePath);
    unicodeTexture << "texture";
    unicodeTexture.close();
    const std::filesystem::path unicodeCtiPath = unicodeCtcDirectory / "legacy.cti";
    std::ofstream unicodeCti(unicodeCtiPath);
    unicodeCti << "[item]\nLegacy Unicode Repaint\nBody\n" << encodedDirectoryName << ".dds\n";
    unicodeCti.close();
    const std::vector<ModelCtcTemplate> unicodeCtcTemplates = {
        {"Body", "Texture\\" + encodedDirectoryName, 0}};
    const std::vector<openbus::config::VehicleAppearance> unicodeCtcAppearances =
        openbus::config::discoverVehicleAppearances(busPath, vehiclesDirectory,
                                                    unicodeCtcTemplates);
    std::string expectedUnicodeTexturePath =
        openbus::pathToUtf8(std::filesystem::absolute(unicodeTexturePath).lexically_normal());
    std::replace(expectedUnicodeTexturePath.begin(), expectedUnicodeTexturePath.end(), '\\', '/');
    const bool passed =
        utf16Hof.globalStrings == std::vector<std::string>{"First", "", "Third"} &&
        invalidSetvarRejected &&
#ifdef _WIN32
        differentlyCasedAppearances.size() == appearances.size() &&
#endif
        ctcAppearances.size() == 1 && ctcAppearances[0].name == "CTC Repaint" &&
        ctcAppearances[0].textureReplacements.at("body") ==
            std::filesystem::absolute(ctcDirectory / "scoped.dds").generic_string() &&
        unicodeCtcAppearances.size() == 1 &&
        unicodeCtcAppearances[0].name == "Legacy Unicode Repaint" &&
        unicodeCtcAppearances[0].textureReplacements.at("body") == expectedUnicodeTexturePath &&
        vehicles.size() == 1 && vehicles[0].manufacturer == "Example Motors" &&
        vehicles[0].type == "City Bus" && vehicles[0].defaultAppearance == "Default Paint" &&
        appearances.size() == 3 && defaultAppearance != nullptr &&
        defaultAppearance->textureReplacements.at("body") ==
            std::filesystem::absolute(textureDirectory / "default.dds").generic_string() &&
        defaultAppearance->variableReplacements.at("vis_default_paint") == 1.0F &&
        redAppearance != appearances.end() && redAppearance->textureReplacements.size() == 2 &&
        redAppearance->textureReplacements.at("body") ==
            std::filesystem::absolute(textureDirectory / "red.dds").generic_string() &&
        redAppearance->variableReplacements.at("vis_red_livery") == 0.5F &&
        blueAppearance != appearances.end() &&
        blueAppearance->textureReplacements.at("body") ==
            std::filesystem::absolute(parentTexturePath).generic_string() &&
        depots.size() == 1 && depots[0].name == "Example Depot" && depots[0].path == hofPath &&
        allDepots.size() == 2 && parsedHof.routes.size() == 1 &&
        parsedHof.routes[0].code == "1001" && parsedHof.routes[0].line == "100" &&
        parsedHof.routes[0].busstopIdents == std::vector<std::string>({"STOP_A", "STOP_B"}) &&
        std::ranges::any_of(allDepots, [&](const openbus::config::VehicleDepot& depot) {
            return depot.name == "Other Depot" && depot.path == otherHofPath;
        });
    openbus::probe::removeProbeDirectory(root);
    if (!passed) {
        std::cerr << "Vehicle catalog discovery failed\n";
        return 1;
    }
    return 0;
} catch (const std::exception& error) {
    std::cerr << "Vehicle catalog probe threw: " << error.what() << '\n';
    return 1;
}
