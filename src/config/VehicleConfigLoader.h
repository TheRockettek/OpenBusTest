#pragma once

#include "core/BusTypes.h"
#include "config/ConfigurationTypes.h"
#include "config/ModelConfigTypes.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

enum class VehicleFileKind { Vehicle, Bus };

enum class VehicleCameraKind { Driver, Passenger, Reflexion, Reflexion2 };

struct VehicleCamera {
    VehicleCameraKind kind = VehicleCameraKind::Driver;
    std::array<double, 3> position = {};
    double orbitDistance = 0.0;
    double fieldOfView = 0.0;
    double pan = 0.0;
    double tilt = 0.0;
    // Reflection cameras re-aim as the player's eye moves unless authored with a *_static keyword.
    bool followsViewer = true;
};

struct VehicleViewEntry {
    int viewIndex = -1;
    // Empty for the parameterless marker on a driver camera.
    std::string label;
};

struct ConstantCurvePoint {
    float x = 0.0F;
    float y = 0.0F;
};

struct ConstantCurve {
    std::string name;
    std::vector<ConstantCurvePoint> points;
};

struct PassengerCabinPosition {
    std::array<double, 3> position = {};
    double seatHeight = 0.0;
    double rotationDegrees = 0.0;
    bool driver = false;
    std::array<int, 4> interiorLightIndexes = {-1, -1, -1, -1};
};

struct PassengerTicketSaleMachine {
    int index = 0;
    std::array<double, 3> position = {};
};

struct PassengerCabinStamper {
    int index = 0;
    std::array<double, 3> position = {};
};

struct PassengerTicketSalePoint {
    std::array<double, 3> position = {};
    std::array<double, 2> variation = {};
    std::string animationParent;
};

struct PassengerPathPoint {
    int index = -1;
    std::array<double, 3> position = {};
};

struct PassengerPathLink {
    int from = -1;
    int to = -1;
    bool oneWay = false;
    int stepSoundPackIndex = -1;
};

struct VehicleCouplingCharacter {
    double alphaDegrees = 0.0;
    double minimumBetaDegrees = 0.0;
    double maximumBetaDegrees = 0.0;
    int type = 0;
};

struct VehicleCouplingReference {
    std::filesystem::path vehicleConfigPath;
    bool flag = false;
};

struct VehicleContactShoeMetadata {
    std::uint8_t firstValue = 0;
    std::array<double, 4> numericValues = {};
    std::uint8_t lastValue = 0;
};

enum class VehicleControlCableSide { Left, Right, Center };

struct VehicleControlCable {
    VehicleControlCableSide side = VehicleControlCableSide::Center;
    int number = 0;
    std::string readVariable;
    std::string writeVariable;
    std::string couplingVariable;
};

struct VehicleConfig {
    VehicleFileKind kind = VehicleFileKind::Vehicle;
    std::filesystem::path sourcePath;
    std::string friendlyManufacturer;
    std::string friendlyVehicleName;
    std::string friendlyDefaultPaint;
    std::optional<std::array<std::string, 3>> inverseFriendlyName;
    std::string description;
    std::optional<int> vehicleType;
    bool hasFixedMarker = false;
    bool hasScriptShareMarker = false;
    std::optional<std::array<double, 2>> rowdyFactorInputs;
    std::optional<std::array<double, 3>> sinusInputs;
    std::optional<std::array<double, 7>> railBodyOscillationInputs;
    std::vector<VehicleContactShoeMetadata> contactShoes;
    std::filesystem::path modelPath;
    std::vector<VehicleCamera> cameras;
    std::vector<VehicleViewEntry> scheduleViews;
    std::vector<VehicleViewEntry> ticketSellingViews;
    int standardDriverCamera = -1;
    std::array<double, 3> outsideCameraCenter = {};
    bool hasOutsideCameraCenter = false;
    std::vector<BusAxle> axles;
    double massTonnes = 0.0;
    // Optional constant rolling-resistance force from BUS [rollwiderstand], in newtons.
    std::optional<double> rollingResistanceForceNewtons;
    double centerOfGravityHeight = 0.0;
    bool hasCenterOfGravityHeight = false;
    std::optional<std::array<double, 3>> centerOfGravity;
    std::optional<double> longitudinalRotationPoint;
    double aiDeltaHeight = 0.0;
    bool hasAiDeltaHeight = false;
    double inverseMinimumTurnRadius = 0.0;
    bool hasInverseMinimumTurnRadius = false;
    // Parsed AI parameters; the current AI runtime does not consume them.
    std::array<double, 5> aiBrakePerformance = {1.6, 0.6, 0.3, 0.2, 0.0};
    bool hasAiBrakePerformance = false;
    std::optional<int> aiVehicleType;
    std::optional<std::array<std::string, 2>> frontCouplingPayload;
    std::optional<std::array<double, 3>> frontCouplingPoint;
    std::optional<std::array<double, 3>> rearCouplingPoint;
    std::optional<VehicleCouplingCharacter> frontCouplingCharacter;
    std::optional<VehicleCouplingReference> rearCouplingReference;
    bool coupleFrontOpenForSound = false;
    std::vector<VehicleControlCable> frontControlCables;
    std::vector<VehicleControlCable> rearControlCables;
    double wheelHalfWidth = 0.0;
    bool hasWheelHalfWidth = false;
    bool articulated = false;
    bool hasArticulated = false;
    std::array<double, 3> momentOfInertia = {};
    std::array<double, 6> boundingBox = {};
    bool hasBoundingBox = false;
    std::vector<std::string> scripts;
    std::vector<std::string> variableLists;
    std::vector<std::string> stringVariableLists;
    std::vector<std::string> constantFiles;
    std::filesystem::path soundConfigPath;
    std::filesystem::path soundAiConfigPath;
    std::filesystem::path pathsConfigPath;
    ConfigurationDiagnostics pathsDiagnostics;
    std::filesystem::path passengerCabinConfigPath;
    ConfigurationDiagnostics passengerCabinDiagnostics;
    bool passengerCabinLoaded = false;
    std::vector<PassengerCabinPosition> passengerPositions;
    std::optional<PassengerCabinPosition> driverPosition;
    std::vector<int> passengerEntryPathPoints;
    std::vector<int> passengerExitPathPoints;
    std::optional<int> passengerPathPointToNextVehicle;
    std::optional<int> passengerPathPointToPreviousVehicle;
    bool passengerCabinNoTicketSale = false;
    std::vector<PassengerCabinStamper> passengerCabinStampers;
    std::vector<PassengerTicketSaleMachine> passengerTicketSaleMachines;
    std::optional<PassengerTicketSalePoint> passengerTicketMoneyPoint;
    std::optional<PassengerTicketSalePoint> passengerTicketChangePoint;
    bool passengerPathsLoaded = false;
    std::vector<PassengerPathPoint> passengerPathPoints;
    std::vector<PassengerPathLink> passengerPathLinks;
    std::vector<std::vector<std::string>> passengerStepSoundPacks;
    int passengerPathNextStepSound = -1;
    std::vector<double> passengerPathNextRoomHeights;
    std::filesystem::path numberConfigPath;
    ConfigurationDiagnostics numberDiagnostics;
    std::filesystem::path registrationListConfigPath;
    ConfigurationDiagnostics registrationListDiagnostics;
    bool registrationListsLoaded = false;
    // The [number] fleet identifiers and [registration_list] plate strings
    // are parallel, order-preserving lists.
    std::vector<std::string> vehicleNumbers;
    std::vector<std::string> registrationNumbers;
    std::size_t selectedRegistrationIndex = 0;
    std::string selectedVehicleNumber;
    std::string selectedRegistration;
    bool registrationAutomatic = false;
    std::string registrationPrefix;
    bool registrationFree = false;
    int odometerInitialYear = 0;
    double odometerInitialKilometres = 0.0;
    bool hasOdometerInitial = false;
    std::vector<std::string> floatVariables;
    std::vector<std::string> stringVariables;
    std::unordered_map<std::string, float> constants;
    std::unordered_map<std::string, ConstantCurve> curves;
    ConfigurationDiagnostics diagnostics;
};

struct VehicleRegistrationSelection {
    std::optional<std::string> vehicleNumber;
    std::optional<std::string> registration;
};

// Parses a vehicle or bus file and collects file and record errors in diagnostics.
VehicleConfig loadVehicleConfig(const std::filesystem::path& configPath, VehicleFileKind kind,
                                bool convertScripts = true);
// Uses the bounding box when present, otherwise the model-Y span between both coupling anchors.
// The fallback supports rail assets that omit a collision box but author their couplers.
std::optional<double>
vehicleLongitudinalFootprintMeters(const VehicleConfig& configuration) noexcept;
// Loads passenger positions from a cabin file into the supplied configuration.
void loadPassengerCabinConfiguration(VehicleConfig& configuration);
// Loads a configuration's referenced variable/constant files and prepares its OSC script paths.
void prepareScriptConfiguration(VehicleConfig& configuration, bool convertScripts = true);
// Returns the shortest directed path through passenger links, or empty if no route exists.
std::vector<int> passengerPathRoute(const std::vector<PassengerPathPoint>& points,
                                    const std::vector<PassengerPathLink>& links, int fromPoint,
                                    int toPoint);
// Selects the best reachable exit for a seat, falling back to the nearest exit by distance.
std::optional<std::size_t> passengerExitDoorForSeat(const VehicleConfig& configuration,
                                                    std::size_t seatIndex,
                                                    std::size_t maximumDoorCount);
// Maps each nonzero path segment to its link at normalized cumulative 3D progress.
std::vector<std::pair<double, std::optional<std::size_t>>>
passengerPathLinkProgressProfile(const std::vector<std::array<double, 3>>& path,
                                 const std::vector<std::optional<std::size_t>>& segmentLinks);
// Looks up the link at finite progress, clamping progress to the range [0, 1].
std::optional<std::size_t>
passengerPathLinkAtProgress(const std::vector<std::array<double, 3>>& path,
                            const std::vector<std::optional<std::size_t>>& segmentLinks,
                            double progress);
// Returns the paired number/registration count, or the longer list when only one exists.
std::size_t registrationOptionCount(const VehicleConfig& configuration);
// Selects the parallel number/plate entry, wrapping within their paired range.
void selectRegistrationAtIndex(VehicleConfig& configuration, std::size_t index);
// Resolves list-backed or free-entry identifiers using the configuration's registration mode.
VehicleRegistrationSelection vehicleRegistrationSelectionAtIndex(const VehicleConfig& configuration,
                                                                 std::size_t index,
                                                                 std::string_view freeVehicleNumber,
                                                                 std::string_view freeRegistration);
// Returns the array index of the requested driver-camera ordinal, if present.
std::optional<std::size_t>
vehicleCameraArrayIndexForDriverView(const std::vector<VehicleCamera>& cameras, int viewIndex);
// Prefers the AI sound file for AI vehicles and otherwise returns the regular sound file.
std::filesystem::path soundConfigPathForVehicle(const VehicleConfig& configuration,
                                                bool isAiVehicle);
// Applies the configured AI height offset without changing other placement values.
VehiclePlacement placementForVehicle(const VehicleConfig& configuration,
                                     const VehiclePlacement& placement, bool isAiVehicle);

namespace openbus::scripting {
class Vehicle;
}

// Loads a vehicle model configuration with the supplied vehicle script variables.
ModelConfig loadVehicleModelConfig(const std::filesystem::path& configPath,
                                   const std::filesystem::path& modelRoot,
                                   openbus::scripting::Vehicle& variables);
