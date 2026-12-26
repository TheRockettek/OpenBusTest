#include "app/vehicle/VehicleDefinition.h"
#include "core/Logger.h"
#include "map/traffic/MapTrafficRuntime.h"
#include "render/math/MatrixMath.h"
#include "ProbeTempDirectory.h"

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <numbers>

int main() {
    using namespace openbus::rendering;
    const auto clearEnvironment = [](const char* name) {
#ifdef _WIN32
        return _putenv_s(name, "") == 0;
#else
        return unsetenv(name) == 0;
#endif
    };
    if (!clearEnvironment("OPENBUS_REGISTRATION") ||
        !clearEnvironment("OPENBUS_REGISTRATION_INDEX")) {
        std::cerr << "Could not clear registration overrides for the probe\n";
        return 1;
    }

    VehicleConfig automaticRegistration;
    automaticRegistration.sourcePath = "automatic.bus";
    automaticRegistration.registrationAutomatic = true;
    automaticRegistration.registrationPrefix = "AUTO-";
    const VehiclePlacement registrationPlacement{{12.0, 34.0, 0.0}, 90.0};
    selectRuntimeRegistration(automaticRegistration, registrationPlacement);
    const std::string firstAutomaticRegistration = automaticRegistration.selectedRegistration;
    selectRuntimeRegistration(automaticRegistration, registrationPlacement);
    if (firstAutomaticRegistration.size() != 8 ||
        firstAutomaticRegistration.rfind("AUTO-", 0) != 0 ||
        automaticRegistration.selectedRegistration != firstAutomaticRegistration) {
        std::cerr << "Automatic registration is not prefixed and placement-deterministic\n";
        return 1;
    }
    VehicleConfig freeRegistration = automaticRegistration;
    freeRegistration.registrationFree = true;
    freeRegistration.vehicleNumbers = {"fleet-7"};
    freeRegistration.registrationNumbers = {"MANUAL-7"};
    selectRuntimeRegistration(freeRegistration, registrationPlacement);
    if (freeRegistration.selectedVehicleNumber != "fleet-7" ||
        freeRegistration.selectedRegistration != "MANUAL-7") {
        std::cerr << "Free registration did not take precedence over automatic registration\n";
        return 1;
    }

    for (const double heading : {0.0, 0.5, std::numbers::pi / 2.0, std::numbers::pi,
                                 -std::numbers::pi / 2.0}) {
        for (const double rise : {-1.0, 0.0, 1.0}) {
            for (const double rollDegrees : {-8.0, 0.0, 8.0}) {
                openbus::map::MapTrafficRouteSegment segment;
                segment.points = {{0.0, 0.0, 0.0},
                                  {10.0 * std::sin(heading), 10.0 * std::cos(heading), rise}};
                openbus::map::MapTrafficRoute route;
                route.segments = {segment};
                route.totalLength = std::hypot(10.0, rise);
                route.cumulativeEndDistances = {route.totalLength};
                const auto pose = openbus::map::sampleMapTrafficRoute(route, 5.0, 0.0);
                if (!pose) {
                    std::cerr << "Could not sample graded traffic route\n";
                    return 1;
                }
                const VehiclePlacement placement{
                    pose->position,
                    openbus::map::mapTrafficHeadingToVehicleYawDegrees(pose->headingRadians),
                    pose->pitchRadians * 180.0 / std::numbers::pi, rollDegrees};
                const VehiclePlacement modelRoot = makeModelRootPlacement(placement, 0.0);
                Matrix4 transform = translationMatrix(modelRoot.position);
                transform = multiplyMatrix4(
                    transform, rotationMatrix(placement.yawDegrees, 0.0, 0.0, 1.0));
                transform = multiplyMatrix4(
                    transform, rotationMatrix(-placement.pitchDegrees, 0.0, 1.0, 0.0));
                transform = multiplyMatrix4(
                    transform, rotationMatrix(placement.rollDegrees, 1.0, 0.0, 0.0));
                const auto forward = transformPoint(transform, {1.0, 0.0, 0.0, 0.0});
                const std::array<double, 3> expectedForward = {
                    10.0 * std::sin(heading) / route.totalLength,
                    10.0 * std::cos(heading) / route.totalLength, rise / route.totalLength};
                for (std::size_t axis = 0; axis < expectedForward.size(); ++axis) {
                    if (std::abs(forward[axis] - expectedForward[axis]) > 1.0e-8) {
                        std::cerr << "Rendered vehicle forward does not follow road grade: heading="
                                  << heading << " rise=" << rise << " roll=" << rollDegrees << '\n';
                        return 1;
                    }
                }
                const auto left = transformPoint(transform, {0.0, 1.0, 0.0, 0.0});
                const double expectedLeftZ =
                    std::cos(pose->pitchRadians) *
                    std::sin(rollDegrees * std::numbers::pi / 180.0);
                if (std::abs(left[2] - expectedLeftZ) > 1.0e-8) {
                    std::cerr << "Rendered vehicle bank is not relative to its travel direction\n";
                    return 1;
                }
            }
        }
    }
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("openbus_vehicle_definition_probe");
    std::filesystem::create_directories(root / "model");
    const std::string logPath = (root / "diagnostics.log").string();
#ifdef _WIN32
    if (_putenv_s("OPENBUS_LOG_FILE", logPath.c_str()) != 0) {
#else
    if (setenv("OPENBUS_LOG_FILE", logPath.c_str(), 1) != 0) {
#endif
        std::cerr << "Could not configure diagnostic log path\n";
        return 1;
    }

    const std::filesystem::path vehicleConfigPath = root / "ai_car.ovh";
    std::ofstream vehicleConfig(vehicleConfigPath);
    vehicleConfig << "[friendlyname]\nTest\nAI car\nDefault\n"
                     "[model]\nmodel/model.cfg\n"
                     "[passengercabin]\nmodel/cabin.cfg\n"
                     "[paths]\nmodel/paths.cfg\n"
                     "[cog]\n0.1\n0\n1.2\n"
                     "[rot_pnt_long]\n-2\n"
                     "[rowdy_factor]\n0.5\n0.5\n"
                     "[unknown_probe_keyword]\n";
    vehicleConfig.close();

    std::ofstream cabin(root / "model/cabin.cfg");
    cabin << "[passpos]\n0\n0\n0\n0\n0\n"
             "[linktonextveh]\n0\n";
    cabin.close();
    std::ofstream paths(root / "model/paths.cfg");
    paths << "0\n[pathpnt]\n0\n0\n0\n"
             "[stepsoundpack]\n0\n"
             "[next_roomheight]\n1.8\n";
    paths.close();

    std::ofstream modelConfig(root / "model/model.cfg");
    modelConfig << "[mesh]\ncar.o3d\n";
    modelConfig.close();
    std::ofstream mesh(root / "model/car.o3d", std::ios::binary);
    mesh.close();

    const std::filesystem::path modelConfigPath = root / "model/model.cfg";
    const std::shared_ptr<const SharedVehicleDefinition> definition =
        sharedVehicleDefinition(vehicleConfigPath, modelConfigPath, VehicleFileKind::Vehicle);
    const auto repeatedDefinition =
        sharedVehicleDefinition(vehicleConfigPath, modelConfigPath, VehicleFileKind::Vehicle);
    const std::filesystem::path caseVariantPath = root / "model/MODEL.CFG";
    const bool distinctCasePaths = !std::filesystem::exists(caseVariantPath);
    if (distinctCasePaths) {
        std::ofstream caseVariant(caseVariantPath);
        caseVariant << "[mesh]\nvariant.o3d\n";
        caseVariant.close();
        std::ofstream variantMesh(root / "model/variant.o3d", std::ios::binary);
        variantMesh.close();
    }
    const auto caseVariant =
        sharedVehicleDefinition(vehicleConfigPath, caseVariantPath, VehicleFileKind::Vehicle);
    const bool cacheIdentityPreserved =
        repeatedDefinition == definition && caseVariant != definition &&
        caseVariant->cacheKey != definition->cacheKey &&
        (!distinctCasePaths ||
         (caseVariant->modelConfiguration.parts.size() == 1 &&
          caseVariant->modelConfiguration.parts[0].objPath == root / "model/variant.o3d"));
    const bool loaded = definition->vehicleConfiguration.friendlyVehicleName == "AI car" &&
                        !definition->vehicleConfiguration.diagnostics.hasErrors() &&
                        definition->modelConfigPath == modelConfigPath &&
                        definition->modelRoot == root / "model" &&
                        !definition->modelConfiguration.diagnostics.hasErrors() &&
                        definition->modelConfiguration.parts.size() == 1 &&
                        definition->modelConfiguration.parts[0].objPath == root / "model/car.o3d" &&
                        definition->modelConfiguration.parts[0].color ==
                            std::array<double, 3>{1.0, 1.0, 1.0};
    Logger::Flush();
    std::ifstream logInput(logPath);
    const std::string log((std::istreambuf_iterator<char>(logInput)),
                          std::istreambuf_iterator<char>());
    const bool diagnosticsLogged =
        log.find("[cog]: horizontal center-of-gravity offsets are retained but not applied") !=
            std::string::npos &&
        log.find("Configuration tag [model] recognized and active") != std::string::npos &&
        log.find("Configuration tag [rot_pnt_long] recognized but ignored") !=
            std::string::npos &&
        log.find("Configuration tag [rowdy_factor] recognized but ignored") !=
            std::string::npos &&
        log.find("Configuration tag [passpos] recognized and active") !=
            std::string::npos &&
        log.find("Configuration tag [linktonextveh] recognized but ignored") !=
            std::string::npos &&
        log.find("Configuration tag [pathpnt] recognized and active") !=
            std::string::npos &&
        log.find("Configuration tag [stepsoundpack] recognized and active") !=
            std::string::npos &&
        log.find("Configuration tag [next_roomheight] recognized but ignored") !=
            std::string::npos &&
        log.find("Configuration tag [unknown_probe_keyword] unknown") != std::string::npos;
    logInput.close();

    const std::filesystem::path nestedModelRoot = root / "nested" / "Model";
    const std::filesystem::path nestedModelConfigPath =
        nestedModelRoot / "Configuration Files" / "B7TL" / "model.cfg";
    std::filesystem::create_directories(nestedModelConfigPath.parent_path());
    std::ofstream nestedModelConfig(nestedModelConfigPath);
    nestedModelConfig << "[mesh]\nbody.o3d\n";
    nestedModelConfig.close();
    std::ofstream nestedMesh(nestedModelRoot / "body.o3d", std::ios::binary);
    nestedMesh.close();
    const std::shared_ptr<const SharedVehicleDefinition> nestedDefinition =
        sharedVehicleDefinition(vehicleConfigPath, nestedModelConfigPath, VehicleFileKind::Vehicle);
    const bool nestedModelRootResolved =
        nestedDefinition->modelRoot == nestedModelRoot &&
        nestedDefinition->modelConfiguration.parts.size() == 1 &&
        nestedDefinition->modelConfiguration.parts[0].objPath == nestedModelRoot / "body.o3d";
    openbus::probe::removeProbeDirectory(root);

    if (!loaded || !diagnosticsLogged || !nestedModelRootResolved || !cacheIdentityPreserved) {
        std::cerr << "Shared vehicle definition probe failed: loaded=" << loaded
                  << ", diagnosticsLogged=" << diagnosticsLogged
                  << ", nestedModelRootResolved=" << nestedModelRootResolved
                  << ", cacheIdentityPreserved=" << cacheIdentityPreserved << '\n';
        for (const ConfigurationDiagnostic& diagnostic :
             definition->vehicleConfiguration.diagnostics.entries) {
            std::cerr << diagnostic.keyword << ": " << diagnostic.message << '\n';
        }
        for (const ConfigurationDiagnostic& diagnostic :
             definition->modelConfiguration.diagnostics.entries) {
            std::cerr << "model " << diagnostic.keyword << ": " << diagnostic.message << '\n';
        }
        return 1;
    }
    return 0;
}
