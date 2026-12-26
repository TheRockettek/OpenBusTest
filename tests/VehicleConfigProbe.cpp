#include "config/VehicleConfigLoader.h"
#include "core/Variables.h"
#include "osc/OscConverter.h"
#include "physics/BusConfiguration.h"
#include "ProbeTempDirectory.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <vector>

int main(int argc, char** argv) {
    if (argc >= 3 && std::string(argv[1]) == "--inspect-ticket-points") {
        bool passed = true;
        for (int index = 2; index < argc; ++index) {
            VehicleConfig parsed;
            parsed.passengerCabinConfigPath = argv[index];
            loadPassengerCabinConfiguration(parsed);
            for (const ConfigurationDiagnostic& diagnostic : parsed.diagnostics.entries) {
                if (diagnostic.severity == ConfigurationDiagnostic::Severity::Error) {
                    std::cerr << argv[index] << ':' << diagnostic.line << " [" << diagnostic.keyword
                              << "] " << diagnostic.message << '\n';
                    passed = false;
                }
            }
            passed &= parsed.passengerCabinLoaded && parsed.passengerTicketMoneyPoint &&
                      parsed.passengerTicketChangePoint;
            std::cout << argv[index]
                      << ": money_point=" << parsed.passengerTicketMoneyPoint.has_value()
                      << " change_point=" << parsed.passengerTicketChangePoint.has_value() << '\n';
        }
        return passed ? 0 : 1;
    }
    if (argc >= 3 && std::string(argv[1]) == "--inspect-view-markers") {
        bool passed = true;
        for (int index = 2; index < argc; ++index) {
            const VehicleConfig parsed =
                loadVehicleConfig(argv[index], VehicleFileKind::Bus, false);
            for (const ConfigurationDiagnostic& diagnostic : parsed.diagnostics.entries) {
                if (diagnostic.severity == ConfigurationDiagnostic::Severity::Error &&
                    (diagnostic.keyword == "view_schedule" ||
                     diagnostic.keyword == "view_ticketselling" ||
                     diagnostic.keyword == "ticket_sale" ||
                     diagnostic.keyword == "ticket_sale_money_point" ||
                     diagnostic.keyword == "ticket_sale_change_point" ||
                     diagnostic.keyword == "ticket_sale_money_point_2" ||
                     diagnostic.keyword == "ticket_sale_change_point_2")) {
                    std::cerr << argv[index] << ':' << diagnostic.line << " ["
                              << diagnostic.keyword << "] " << diagnostic.message << '\n';
                    passed = false;
                }
            }
            std::cout << argv[index] << ": schedule=" << parsed.scheduleViews.size()
                      << " ticket=" << parsed.ticketSellingViews.size()
                      << " ticket_machines=" << parsed.passengerTicketSaleMachines.size()
                      << " stampers=" << parsed.passengerCabinStampers.size()
                      << " money_point=" << parsed.passengerTicketMoneyPoint.has_value()
                      << " change_point=" << parsed.passengerTicketChangePoint.has_value()
                      << " schedule_indices=";
            for (const VehicleViewEntry& view : parsed.scheduleViews) {
                std::cout << view.viewIndex << ',';
            }
            std::cout << " ticket_indices=";
            for (const VehicleViewEntry& view : parsed.ticketSellingViews) {
                std::cout << view.viewIndex << ',';
            }
            std::cout << '\n';
            passed &= !parsed.scheduleViews.empty() && !parsed.ticketSellingViews.empty();
        }
        return passed ? 0 : 1;
    }
    const std::filesystem::path root =
        openbus::probe::makeProbeDirectory("openbus_vehicle_config_probe");
    std::filesystem::create_directories(root);
    std::filesystem::create_directories(root / "model");
    std::filesystem::create_directories(root / "Script");
    const std::filesystem::path configPath = root / "bus.bus";
    const std::filesystem::path scriptPath = root / "Script" / "Engine.OSC";
    std::ofstream script(scriptPath);
    script << "{init}\n{end}\n";
    script.close();
    std::ofstream cabin(root / "model/cabin.cfg");
    cabin << "[entry]\n0\n"
             "[exit]\n4\n"
             "[drivpos]\n0.7\n4.8\n1.5\n0.4\n0\n"
             "[illumination_interior]\n1\n2\n3\n4\n"
             "[passpos]\n0.9\n3.9\n1.8\n0.3\n0\n"
             "[linkToPrevVeh]\n16\n"
             "[linkToNextVeh]\n0\n"
             "[noticketsale]\n"
             "[stamper]\n7\n0.57833\n3.90257\n1.757\n"
             "[ticket_sale]\n2\n0.14959\n6.12376\n1.615\n"
             "[ticket_sale_money_point_2]\n-0.126\n5.747\n1.49\n0.05\n-0.08\nfahrertuer\n"
             "[ticket_sale_change_point_2]\n-0.216\n5.46375\n1.319\n0.03\n0.03\nfahrertuer\n";
    cabin.close();
    const std::filesystem::path cabinWithoutParentPath = root / "model/cabin-without-parent.cfg";
    {
        std::ofstream cabinWithoutParentFile(cabinWithoutParentPath);
        cabinWithoutParentFile << "[ticket_sale_money_point_2]\n0\n1\n2\n0.05\n-0.05\n"
                                  "[ticket_sale_change_point_2]\n3\n4\n5\n0.01\n0.01\n";
    }
    VehicleConfig cabinWithoutParent;
    cabinWithoutParent.passengerCabinConfigPath = cabinWithoutParentPath;
    loadPassengerCabinConfiguration(cabinWithoutParent);
    // Five-field legacy records must not consume descriptive text or a following
    // record as the optional animation parent supported by the _2 form.
    const std::filesystem::path legacyCabinPath = root / "model/legacy-cabin.cfg";
    {
        std::ofstream legacyCabin(legacyCabinPath);
        legacyCabin << "[ticket_sale_money_point]\n0.130\n4.732\n1.492\n0.06\n-0.1\n"
                       "Driver seat follows\n"
                       "[ticket_sale_change_point]\n0.195\n4.562\n1.285\n0.03\n0.03\n"
                       "[drivpos]\n-0.7\n4.4\n1.2\n0.4\n0\n";
    }
    VehicleConfig legacyCabin;
    legacyCabin.passengerCabinConfigPath = legacyCabinPath;
    loadPassengerCabinConfiguration(legacyCabin);
    if (legacyCabin.diagnostics.hasErrors() || !legacyCabin.passengerCabinLoaded ||
        !legacyCabin.passengerTicketMoneyPoint || !legacyCabin.passengerTicketChangePoint ||
        legacyCabin.passengerTicketMoneyPoint->position !=
            std::array<double, 3>{0.130, 4.732, 1.492} ||
        legacyCabin.passengerTicketMoneyPoint->variation != std::array<double, 2>{0.06, -0.1} ||
        !legacyCabin.passengerTicketMoneyPoint->animationParent.empty() ||
        legacyCabin.passengerTicketChangePoint->position !=
            std::array<double, 3>{0.195, 4.562, 1.285} ||
        legacyCabin.passengerTicketChangePoint->variation != std::array<double, 2>{0.03, 0.03} ||
        !legacyCabin.passengerTicketChangePoint->animationParent.empty() ||
        !legacyCabin.driverPosition) {
        std::cerr << "Legacy ticket-sale points did not retain their five-field payloads\n";
        return 1;
    }
    // Later valid records replace earlier forms in source order. Invalid records
    // must preserve the last valid point and leave the following keyword unread.
    const std::filesystem::path mixedCabinPath = root / "model/mixed-cabin.cfg";
    {
        std::ofstream mixedCabin(mixedCabinPath);
        mixedCabin << "[ticket_sale_money_point_2]\n1\n2\n3\n0\n0\nCabDoor\n"
                      "[ticket_sale_money_point]\n4\n5\n6\n-0.1\n0.2\n"
                      "[ticket_sale_change_point]\n7\n8\n9\n0\n0\n"
                      "[ticket_sale_change_point_2]\n10\n11\n12\n0\n0\nCabDoor\n"
                      "[ticket_sale_money_point]\n1\n2\n3\nNaN\n0\n"
                      "[ticket_sale_change_point]\n1\n2\n"
                      "[entry]\n3\n";
    }
    VehicleConfig mixedCabin;
    mixedCabin.passengerCabinConfigPath = mixedCabinPath;
    loadPassengerCabinConfiguration(mixedCabin);
    if (!mixedCabin.diagnostics.hasErrors() || !mixedCabin.passengerTicketMoneyPoint ||
        mixedCabin.passengerTicketMoneyPoint->position != std::array<double, 3>{4, 5, 6} ||
        !mixedCabin.passengerTicketMoneyPoint->animationParent.empty() ||
        !mixedCabin.passengerTicketChangePoint ||
        mixedCabin.passengerTicketChangePoint->position != std::array<double, 3>{10, 11, 12} ||
        mixedCabin.passengerTicketChangePoint->animationParent != "CabDoor" ||
        mixedCabin.passengerEntryPathPoints != std::vector<int>{3}) {
        std::cerr << "Mixed or malformed legacy ticket-sale points lost valid state or following "
                     "records\n";
        return 1;
    }
    std::ofstream paths(root / "model/paths.cfg");
    paths << "[stepsoundpack]\n2\nstep_a.wav\nstep_b.wav\n"
             "[stepsoundpack]\n1\nstep_c.wav\n"
             "0 (front door)\n[pathpnt]\n0\n0\n0\n"
             "1\n[pathpnt]\n1\n0\n0\n"
             "[next_stepsound]\n0\n"
             "[pathlink]\n0\n1\n"
             "[next_stepsound]\n1\n"
             "[pathlink_oneway]\n1\n0\n"
             "[next_roomheight]\n1.85\n";
    paths.close();
    std::ofstream numbers(root / "registrations.org");
    numbers << "BUS-001\nBUS-002\n";
    numbers.close();
    std::ofstream registrationList(root / "registration_list.org");
    registrationList << "BUS-002\nBUS-003\n";
    registrationList.close();
    std::ofstream lightsConstants(root / "lights_constfile.txt", std::ios::binary);
    lightsConstants.write("\xEF\xBB\xBF", 3);
    lightsConstants << "[const]\nlights_blinkertime_on\n0.6\n"
                       "[const]\nlights_blinkertime_off\n0.4\n";
    lightsConstants.close();
    std::ofstream config(configPath);
    config << "[friendlyname]\nMercedes-Benz\nCitaro E400\nNight blue\n"
              "[description]\nUrban service bus.\n\n Electric drivetrain. \n[end]\n"
              "[type]\n0\n"
              "[model]\nmodel.cfg\n"
              "[rollwiderstand]\n1250\n"
              "[script]\n1\nscript/engine.osc\n"
              "[boundingbox]\n2.4\n12.0\n3.2\n0.1\n-0.2\n1.4\n"
              "[sound]\nsound/player.cfg\n"
              "[sound_ai]\nsound/ai.cfg\n"
              "[ai_deltaheight]\n0.35\n"
              "[paths]\nmodel/paths.cfg\n"
              "[passengercabin]\nmodel/cabin.cfg\n"
              "[number]\nregistrations.org\n"
              "[registration_list]\nregistration_list.org\n"
              "[constfile]\n1\nlights_constfile.txt\n"
              "[registration_automatic]\nB-TEST \n"
              "[registration_free]\n"
              "[kmcounter_init]\n2026\n1234.5\n";
    config.close();

    const std::filesystem::path presenceOnlyRegistrationPath = root / "automatic-registration.bus";
    {
        std::ofstream presenceOnlyRegistrationFile(presenceOnlyRegistrationPath);
        presenceOnlyRegistrationFile << "[model]\nmodel.cfg\n"
                                       "[registration_automatic]\n\n"
                                       "[kmcounter_init]\n2026\n0\n";
    }
    const VehicleConfig presenceOnlyRegistration =
        loadVehicleConfig(presenceOnlyRegistrationPath, VehicleFileKind::Bus, false);
    const std::filesystem::path userInfoPath = root / "userinfo.bus";
    {
        std::ofstream userInfoConfig(userInfoPath);
        userInfoConfig << "[model]\nmodel/model.cfg\n"
                          "[usrinfo]\nopenbus-test-user-info-sentinel\n"
                          "[friendlyname]\nTest Manufacturer\nTest Bus\nBlue\n";
    }
    const VehicleConfig userInfoVehicle =
        loadVehicleConfig(userInfoPath, VehicleFileKind::Bus, false);
    const std::filesystem::path invalidStepSoundPathsPath =
        root / "model/invalid_step_sound_paths.cfg";
    {
        std::ofstream invalidStepSoundPaths(invalidStepSoundPathsPath);
        invalidStepSoundPaths << "[stepsoundpack]\n1\nstep_a.wav\n"
                                 "[next_stepsound]\n1\n"
                                 "[pathlink]\n0\n1\n";
    }
    const std::filesystem::path invalidStepSoundBusPath = root / "invalid_step_sound.bus";
    {
        std::ofstream invalidStepSoundBus(invalidStepSoundBusPath);
        invalidStepSoundBus << "[model]\nmodel/model.cfg\n"
                               "[paths]\nmodel/invalid_step_sound_paths.cfg\n";
    }
    const VehicleConfig invalidStepSound =
        loadVehicleConfig(invalidStepSoundBusPath, VehicleFileKind::Bus, false);
    const bool invalidStepSoundIndexReported =
        std::any_of(invalidStepSound.pathsDiagnostics.entries.begin(),
                    invalidStepSound.pathsDiagnostics.entries.end(),
                    [](const ConfigurationDiagnostic& diagnostic) {
                        return diagnostic.keyword == "next_stepsound" &&
                               diagnostic.severity == ConfigurationDiagnostic::Severity::Error;
                    });

    const std::filesystem::path viewConfigPath = root / "views.bus";
    {
        std::ofstream viewConfig(viewConfigPath);
        viewConfig << "[model]\nmodel.cfg\n"
                      "[add_camera_pax]\n0\n0\n0\n0\n60\n0\n0\n"
                      "[add_camera_driver]\n0\n0\n0\n0\n60\n0\n0\n"
                      "[view_schedule]\n"
                      "[view_ticketselling]\n";
    }
    const VehicleConfig viewConfig = loadVehicleConfig(viewConfigPath, VehicleFileKind::Bus, false);
    if (viewConfig.diagnostics.hasErrors() || viewConfig.scheduleViews.size() != 1 ||
        viewConfig.ticketSellingViews.size() != 1 || viewConfig.scheduleViews[0].viewIndex != 0 ||
        viewConfig.ticketSellingViews[0].viewIndex != 0 ||
        std::any_of(viewConfig.diagnostics.entries.begin(), viewConfig.diagnostics.entries.end(),
                    [](const ConfigurationDiagnostic& diagnostic) {
                        return diagnostic.keyword == "view_schedule" ||
                               diagnostic.keyword == "view_ticketselling";
                    })) {
        std::cerr << "Configured schedule/ticket views did not retain their driver camera\n";
        return 1;
    }

    const VehicleConfig result = loadVehicleConfig(configPath, VehicleFileKind::Bus);
    VehicleConfig aiSoundFallback = result;
    aiSoundFallback.soundAiConfigPath.clear();
    const VehiclePlacement testPlacement{{1.0, 2.0, 3.0}, 0.0};
    const bool caseMismatchedScriptConverted =
        result.scripts.size() == 1 && std::filesystem::exists(generatedLuaPath(scriptPath));
    VehicleConfig secondRegistration = result;
    selectRegistrationAtIndex(secondRegistration, 1);
    VehicleConfig manualRegistration = result;
    manualRegistration.registrationAutomatic = false;
    manualRegistration.registrationFree = false;
    const VehicleRegistrationSelection manualSelection =
        vehicleRegistrationSelectionAtIndex(manualRegistration, 1, "typed-number", "typed-plate");
    VehicleConfig automaticRegistration = manualRegistration;
    automaticRegistration.registrationAutomatic = true;
    const VehicleRegistrationSelection automaticSelection =
        vehicleRegistrationSelectionAtIndex(automaticRegistration, 1, "typed-number",
                                            "typed-plate");
    const VehicleRegistrationSelection freeSelection =
        vehicleRegistrationSelectionAtIndex(result, 1, "CUSTOM-7", "CUSTOM-PLATE");
    const std::vector<VehicleCamera> cameraLayout = {
        {VehicleCameraKind::Passenger},
        {VehicleCameraKind::Driver},
        {VehicleCameraKind::Reflexion},
        {VehicleCameraKind::Driver},
    };

    const auto writeResistanceConfig = [&](const std::filesystem::path& path,
                                           const std::string& directive) {
        std::ofstream output(path);
        output << "[model]\nmodel.cfg\n" << directive;
    };
    const std::vector<std::string> unsupportedKeywords = {
        "boogies", "new_attachment",
    };
    const std::filesystem::path unsupportedPath = root / "unsupported.bus";
    {
        std::ofstream output(unsupportedPath);
        output << "[model]\nmodel.cfg\n"
                  "[friendlyname_inv]\nMercedes-Benz\nCitaro E400 inverse\nNight blue\n"
                  "[couple_front]\ntrailer.bus\nTRUE\n";
        for (const std::string& keyword : unsupportedKeywords) {
            output << '[' << keyword << "]\n";
            output << "payload\n";
        }
        output << "[couple_front_open_for_sound]\n";
        output << "[unknown_probe_keyword]\npayload\n[rollwiderstand]\n1250\n";
    }
    for (VehicleFileKind kind : {VehicleFileKind::Bus, VehicleFileKind::Vehicle}) {
        const VehicleConfig unsupported = loadVehicleConfig(unsupportedPath, kind, false);
        for (const std::string& keyword : unsupportedKeywords) {
            const auto diagnostic = std::find_if(
                unsupported.diagnostics.entries.begin(), unsupported.diagnostics.entries.end(),
                [&](const ConfigurationDiagnostic& entry) {
                    return entry.keyword == keyword &&
                           entry.severity == ConfigurationDiagnostic::Severity::Warning &&
                           entry.message.find("recognized but unsupported:") == 0;
                });
            if (diagnostic == unsupported.diagnostics.entries.end() || diagnostic->line == 0) {
                std::cerr << "Missing unsupported vehicle keyword diagnostic: " << keyword << '\n';
                return 1;
            }
        }
        const auto unknown = std::find_if(
            unsupported.diagnostics.entries.begin(), unsupported.diagnostics.entries.end(),
            [](const ConfigurationDiagnostic& entry) {
                return entry.keyword == "unknown_probe_keyword" &&
                       entry.message == "unknown vehicle keyword";
            });
        const auto unsupportedSoundCoupling = std::find_if(
            unsupported.diagnostics.entries.begin(), unsupported.diagnostics.entries.end(),
            [](const ConfigurationDiagnostic& entry) {
                return entry.keyword == "couple_front_open_for_sound" &&
                       entry.message.find("recognized but unsupported:") == 0;
            });
        const std::array<std::string, 3> expectedInverseFriendlyName = {
            "Mercedes-Benz", "Citaro E400 inverse", "Night blue"};
        const std::array<std::string, 2> expectedFrontCouplingPayload = {"trailer.bus", "TRUE"};
        if (unsupported.diagnostics.hasErrors() || unknown == unsupported.diagnostics.entries.end() ||
            unsupportedSoundCoupling != unsupported.diagnostics.entries.end() ||
            unsupported.rollingResistanceForceNewtons != 1250.0 ||
            !unsupported.coupleFrontOpenForSound ||
            !unsupported.inverseFriendlyName ||
            *unsupported.inverseFriendlyName != expectedInverseFriendlyName ||
            !unsupported.frontCouplingPayload ||
            *unsupported.frontCouplingPayload != expectedFrontCouplingPayload) {
            std::cerr << "Unsupported vehicle records disrupted later supported directives\n";
            return 1;
        }
    }
    const std::filesystem::path retainedVehicleMetadataPath = root / "retained_vehicle_metadata.bus";
    {
        std::ofstream output(retainedVehicleMetadataPath);
        output << "[model]\nmodel.cfg\n"
                  "[fixed]\n"
                  "[scriptshare]\n"
                  "[rowdy_factor]\n0.25\n0.75\n"
                  "[sinus]\n1.0\n2.0\n3.0\n"
                  "[rail_body_osc]\n1.0\n2.0\n3.0\n4.0\n5.0\n6.0\n7.0\n"
                  "[contact_shoe]\n0\n1.0\n2.0\n3.0\n4.0\n255\n"
                  "[rollwiderstand]\n1250\n";
    }
    const VehicleConfig retainedVehicleMetadata =
        loadVehicleConfig(retainedVehicleMetadataPath, VehicleFileKind::Bus, false);
    const std::array<double, 2> expectedRowdyFactor = {0.25, 0.75};
    const std::array<double, 3> expectedSinusInputs = {1.0, 2.0, 3.0};
    const std::array<double, 7> expectedRailBodyOscillationInputs = {
        1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0};
    const std::array<double, 4> expectedContactShoeNumericValues = {1.0, 2.0, 3.0, 4.0};
    if (retainedVehicleMetadata.diagnostics.hasErrors() ||
        !retainedVehicleMetadata.hasFixedMarker ||
        !retainedVehicleMetadata.hasScriptShareMarker ||
        retainedVehicleMetadata.rowdyFactorInputs != expectedRowdyFactor ||
        retainedVehicleMetadata.sinusInputs != expectedSinusInputs ||
        retainedVehicleMetadata.railBodyOscillationInputs != expectedRailBodyOscillationInputs ||
        retainedVehicleMetadata.contactShoes.size() != 1 ||
        retainedVehicleMetadata.contactShoes.front().firstValue != 0 ||
        retainedVehicleMetadata.contactShoes.front().numericValues !=
            expectedContactShoeNumericValues ||
        retainedVehicleMetadata.contactShoes.front().lastValue != 255 ||
        retainedVehicleMetadata.rollingResistanceForceNewtons != 1250.0) {
        std::cerr << "Vehicle metadata keywords were not retained or disrupted later records\n";
        return 1;
    }
    const std::filesystem::path invalidContactShoePath = root / "invalid_contact_shoe.bus";
    {
        std::ofstream output(invalidContactShoePath);
        output << "[model]\nmodel.cfg\n"
                  "[contact_shoe]\n0\n1.0\n2.0\n3.0\n4.0\n256\n"
                  "[rollwiderstand]\n1400\n";
    }
    const VehicleConfig invalidContactShoe =
        loadVehicleConfig(invalidContactShoePath, VehicleFileKind::Bus, false);
    const bool contactShoeRangeRejected = std::any_of(
        invalidContactShoe.diagnostics.entries.begin(),
        invalidContactShoe.diagnostics.entries.end(),
        [](const ConfigurationDiagnostic& diagnostic) {
            return diagnostic.keyword == "contact_shoe" &&
                   diagnostic.severity == ConfigurationDiagnostic::Severity::Error;
        });
    if (!contactShoeRangeRejected || !invalidContactShoe.contactShoes.empty() ||
        invalidContactShoe.rollingResistanceForceNewtons != 1400.0) {
        std::cerr << "Invalid contact-shoe byte range was not rejected cleanly\n";
        return 1;
    }
    const std::filesystem::path disabledRecordsPath = root / "disabled_records.bus";
    {
        std::ofstream output(disabledRecordsPath);
        output << "[model]\nmodel.cfg\n"
                  "-<DISABLED>-\n"
                  "[ai_brakeperformance]\n1.0\n"
                  "[unknown_disabled_keyword]\nignored\n"
                  "-<ENABLED>-\n"
                  "[rollwiderstand]\n1350\n";
    }
    const VehicleConfig disabledRecords =
        loadVehicleConfig(disabledRecordsPath, VehicleFileKind::Bus, false);
    if (disabledRecords.diagnostics.hasErrors() || disabledRecords.hasAiBrakePerformance ||
        disabledRecords.rollingResistanceForceNewtons != 1350.0 ||
        std::any_of(disabledRecords.diagnostics.entries.begin(),
                    disabledRecords.diagnostics.entries.end(),
                    [](const ConfigurationDiagnostic& diagnostic) {
                        return diagnostic.keyword == "unknown_disabled_keyword";
                    })) {
        std::cerr << "Disabled vehicle records were not skipped through the enabled marker\n";
        return 1;
    }
    const std::filesystem::path caseSensitiveKeywordPath = root / "case_sensitive_keyword.bus";
    {
        std::ofstream output(caseSensitiveKeywordPath);
        output << "[model]\nmodel.cfg\n"
                  "[ROLLWIDERSTAND]\n9999\n"
                  "[rollwiderstand]\n1250\n";
    }
    const VehicleConfig caseSensitiveKeyword =
        loadVehicleConfig(caseSensitiveKeywordPath, VehicleFileKind::Bus, false);
    const bool uppercaseKeywordWasUnknown =
        std::any_of(caseSensitiveKeyword.diagnostics.entries.begin(),
                    caseSensitiveKeyword.diagnostics.entries.end(),
                    [](const ConfigurationDiagnostic& diagnostic) {
                        return diagnostic.keyword == "ROLLWIDERSTAND" &&
                               diagnostic.message == "unknown vehicle keyword";
                    });
    if (caseSensitiveKeyword.diagnostics.hasErrors() || !uppercaseKeywordWasUnknown ||
        caseSensitiveKeyword.rollingResistanceForceNewtons != 1250.0) {
        std::cerr << "Vehicle keyword matching did not preserve native case sensitivity\n";
        return 1;
    }
    const std::filesystem::path caseSensitivePayloadPath = root / "case_sensitive_payload.bus";
    {
        std::ofstream output(caseSensitivePayloadPath);
        output << "[model]\nmodel.cfg\n[couple_back]\ntrailer.bus\nTRUE\n";
    }
    const VehicleConfig caseSensitivePayload =
        loadVehicleConfig(caseSensitivePayloadPath, VehicleFileKind::Bus, false);
    if (!caseSensitivePayload.diagnostics.hasErrors() ||
        caseSensitivePayload.rearCouplingReference) {
        std::cerr << "Coupling flag matching did not preserve native case sensitivity\n";
        return 1;
    }
    const std::filesystem::path caseSensitiveDescriptionPath =
        root / "case_sensitive_description.bus";
    {
        std::ofstream output(caseSensitiveDescriptionPath);
        output << "[model]\nmodel.cfg\n[description]\nDescription\n[END]\n";
    }
    const VehicleConfig caseSensitiveDescription =
        loadVehicleConfig(caseSensitiveDescriptionPath, VehicleFileKind::Bus, false);
    const bool uppercaseDescriptionEndWasRejected = std::any_of(
        caseSensitiveDescription.diagnostics.entries.begin(),
        caseSensitiveDescription.diagnostics.entries.end(),
        [](const ConfigurationDiagnostic& diagnostic) {
            return diagnostic.keyword == "description" && diagnostic.message == "missing [end]";
        });
    if (!uppercaseDescriptionEndWasRejected) {
        std::cerr << "Description termination did not preserve native case sensitivity\n";
        return 1;
    }
    const std::filesystem::path aiMetadataPath = root / "ai_metadata.bus";
    {
        std::ofstream output(aiMetadataPath);
        output << "[model]\nmodel.cfg\n"
                  "[ai_brakeperformance]\n1.7\n0.7\n0.4\n0.3\n0.1\n"
                  "[ai_veh_type]\n255\n"
                  "[rollwiderstand]\n1375\n";
    }
    const VehicleConfig aiMetadata = loadVehicleConfig(aiMetadataPath, VehicleFileKind::Bus, false);
    const std::array<double, 5> expectedAiBrakePerformance = {1.7, 0.7, 0.4, 0.3, 0.1};
    if (aiMetadata.diagnostics.hasErrors() || !aiMetadata.hasAiBrakePerformance ||
        aiMetadata.aiBrakePerformance != expectedAiBrakePerformance ||
        aiMetadata.aiVehicleType != 255 || aiMetadata.rollingResistanceForceNewtons != 1375.0) {
        std::cerr << "AI vehicle parameters were not retained without disrupting later records\n";
        return 1;
    }
    const std::filesystem::path malformedMetadataPath = root / "malformed_metadata.bus";
    {
        std::ofstream output(malformedMetadataPath);
        output << "[model]\nmodel.cfg\n"
                  "[friendlyname_inv]\n"
                  "[rollwiderstand]\n1450\n"
                  "[couple_front]\ntrailer.bus\n"
                  "[ai_brakeperformance]\n1.0\n0.6\n"
                  "[ai_veh_type]\n256\n"
                  "[ai_deltaheight]\n0.25\n";
    }
    const VehicleConfig malformedMetadata =
        loadVehicleConfig(malformedMetadataPath, VehicleFileKind::Bus, false);
    bool inversePayloadError = false;
    bool couplingPayloadError = false;
    bool brakePerformancePayloadError = false;
    bool aiVehicleTypePayloadError = false;
    for (const ConfigurationDiagnostic& diagnostic : malformedMetadata.diagnostics.entries) {
        if (diagnostic.severity != ConfigurationDiagnostic::Severity::Error) {
            continue;
        }
        inversePayloadError |= diagnostic.keyword == "friendlyname_inv";
        couplingPayloadError |= diagnostic.keyword == "couple_front";
        brakePerformancePayloadError |= diagnostic.keyword == "ai_brakeperformance";
        aiVehicleTypePayloadError |= diagnostic.keyword == "ai_veh_type";
    }
    if (!inversePayloadError || !couplingPayloadError || !brakePerformancePayloadError ||
        !aiVehicleTypePayloadError || malformedMetadata.hasAiBrakePerformance ||
        malformedMetadata.aiVehicleType ||
        malformedMetadata.rollingResistanceForceNewtons != 1450.0 ||
        !malformedMetadata.hasAiDeltaHeight || malformedMetadata.frontCouplingPayload) {
        std::cerr << "Malformed metadata records consumed a following vehicle directive\n";
        return 1;
    }
    const std::filesystem::path couplingPointsPath = root / "coupling_points.bus";
    {
        std::ofstream output(couplingPointsPath);
        output << "[model]\nmodel.cfg\n"
                  "[coupling_front]\n0\n4.788\n0.501\n"
                  "[coupling_back]\n0\n-4.331\n0.315\n"
                  "[coupling_front_character]\n52.5\n-20\n20\n1\n"
                  "[couple_back]\ntrailer.bus\nfalse\n"
                  "[control_cable_front]\nL\n4\nfront_read\nfront_write\nfront_coupled\n"
                  "[control_cable_back]\nR\n4\nrear_read\nrear_write\nrear_coupled\n";
    }
    const VehicleConfig couplingPoints =
        loadVehicleConfig(couplingPointsPath, VehicleFileKind::Bus, false);
    const auto cableDiagnostic = std::find_if(
        couplingPoints.diagnostics.entries.begin(), couplingPoints.diagnostics.entries.end(),
        [](const ConfigurationDiagnostic& entry) {
            return (entry.keyword == "control_cable_front" ||
                    entry.keyword == "control_cable_back") &&
                   entry.severity == ConfigurationDiagnostic::Severity::Warning &&
                   entry.message.find("recognized but partially implemented:") == 0;
        });
    if (couplingPoints.diagnostics.hasErrors() ||
        cableDiagnostic == couplingPoints.diagnostics.entries.end() ||
        couplingPoints.frontCouplingPoint != std::array<double, 3>{0.0, 4.788, 0.501} ||
    couplingPoints.rearCouplingPoint != std::array<double, 3>{0.0, -4.331, 0.315} ||
    !couplingPoints.frontCouplingCharacter ||
    couplingPoints.frontCouplingCharacter->alphaDegrees != 52.5 ||
    couplingPoints.frontCouplingCharacter->minimumBetaDegrees != -20.0 ||
    couplingPoints.frontCouplingCharacter->maximumBetaDegrees != 20.0 ||
    couplingPoints.frontCouplingCharacter->type != 1 ||
    !couplingPoints.rearCouplingReference ||
    couplingPoints.rearCouplingReference->vehicleConfigPath != root / "trailer.bus" ||
    couplingPoints.rearCouplingReference->flag ||
    couplingPoints.frontControlCables.size() != 1 ||
    couplingPoints.frontControlCables[0].side != VehicleControlCableSide::Left ||
    couplingPoints.frontControlCables[0].number != 4 ||
    couplingPoints.frontControlCables[0].readVariable != "front_read" ||
    couplingPoints.frontControlCables[0].writeVariable != "front_write" ||
    couplingPoints.frontControlCables[0].couplingVariable != "front_coupled" ||
    couplingPoints.rearControlCables.size() != 1 ||
    couplingPoints.rearControlCables[0].side != VehicleControlCableSide::Right ||
    couplingPoints.rearControlCables[0].number != 4 ||
    couplingPoints.rearControlCables[0].readVariable != "rear_read" ||
    couplingPoints.rearControlCables[0].writeVariable != "rear_write" ||
    couplingPoints.rearControlCables[0].couplingVariable != "rear_coupled") {
        std::cerr << "Vehicle coupling point records were not retained: errors="
                  << couplingPoints.diagnostics.hasErrors() << " front="
                  << couplingPoints.frontCouplingPoint.has_value() << " rear="
                  << couplingPoints.rearCouplingPoint.has_value() << '\n';
        for (const ConfigurationDiagnostic& diagnostic : couplingPoints.diagnostics.entries) {
            std::cerr << diagnostic.keyword << ": " << diagnostic.message << '\n';
        }
        return 1;
    }
    const std::filesystem::path truckCouplingCharacterPath =
        root / "truck_coupling_character.bus";
    {
        std::ofstream output(truckCouplingCharacterPath);
        output << "[model]\nmodel.cfg\n"
                  "[coupling_front_character]\n52.5\n20\n-20\n0\n";
    }
    const VehicleConfig truckCouplingCharacter =
        loadVehicleConfig(truckCouplingCharacterPath, VehicleFileKind::Bus, false);
    if (truckCouplingCharacter.diagnostics.hasErrors() ||
        !truckCouplingCharacter.frontCouplingCharacter ||
        truckCouplingCharacter.frontCouplingCharacter->minimumBetaDegrees != 20.0 ||
        truckCouplingCharacter.frontCouplingCharacter->maximumBetaDegrees != -20.0 ||
        truckCouplingCharacter.frontCouplingCharacter->type != 0) {
        std::cerr << "Unsupported truck coupling character was not retained\n";
        return 1;
    }
    const std::filesystem::path reversedBusCouplingCharacterPath =
        root / "reversed_bus_coupling_character.bus";
    {
        std::ofstream output(reversedBusCouplingCharacterPath);
        output << "[model]\nmodel.cfg\n"
                  "[coupling_front_character]\n52.5\n20\n-20\n1\n";
    }
    const VehicleConfig reversedBusCouplingCharacter =
        loadVehicleConfig(reversedBusCouplingCharacterPath, VehicleFileKind::Bus, false);
    if (!reversedBusCouplingCharacter.diagnostics.hasErrors() ||
        reversedBusCouplingCharacter.frontCouplingCharacter) {
        std::cerr << "Reversed type-1 coupling limits were accepted\n";
        return 1;
    }
    const std::filesystem::path invalidControlCablePath = root / "invalid_control_cable.bus";
    {
        std::ofstream output(invalidControlCablePath);
        output << "[model]\nmodel.cfg\n[control_cable_front]\nX\n-1\nread\nwrite\ncoupled\n";
    }
    const VehicleConfig invalidControlCable =
        loadVehicleConfig(invalidControlCablePath, VehicleFileKind::Bus, false);
    if (!invalidControlCable.diagnostics.hasErrors() ||
        !invalidControlCable.frontControlCables.empty()) {
        std::cerr << "Invalid control-cable record was accepted\n";
        return 1;
    }
    const std::filesystem::path duplicateControlCablePath = root / "duplicate_control_cable.bus";
    {
        std::ofstream output(duplicateControlCablePath);
        output << "[model]\nmodel.cfg\n"
                  "[control_cable_front]\nC\n2\nread_a\nwrite_a\ncoupled_a\n"
                  "[control_cable_front]\nC\n2\nread_b\nwrite_b\ncoupled_b\n";
    }
    const VehicleConfig duplicateControlCable =
        loadVehicleConfig(duplicateControlCablePath, VehicleFileKind::Bus, false);
    const bool duplicateCableWarning = std::any_of(
        duplicateControlCable.diagnostics.entries.begin(),
        duplicateControlCable.diagnostics.entries.end(),
        [](const ConfigurationDiagnostic& diagnostic) {
            return diagnostic.keyword == "control_cable_front" &&
                   diagnostic.message.find("duplicate side and cable number replaces") == 0;
        });
    if (duplicateControlCable.diagnostics.hasErrors() || !duplicateCableWarning ||
        duplicateControlCable.frontControlCables.size() != 1 ||
        duplicateControlCable.frontControlCables.front().readVariable != "read_b") {
        std::cerr << "Duplicate control-cable record did not replace the previous value\n";
        return 1;
    }
    const std::filesystem::path invalidCouplingReferencePath =
        root / "invalid_coupling_reference.bus";
    {
        std::ofstream output(invalidCouplingReferencePath);
        output << "[model]\nmodel.cfg\n[couple_back]\ntrailer.bus\nunknown\n";
    }
    const VehicleConfig invalidCouplingReference =
        loadVehicleConfig(invalidCouplingReferencePath, VehicleFileKind::Bus, false);
    if (!invalidCouplingReference.diagnostics.hasErrors() ||
        invalidCouplingReference.rearCouplingReference) {
        std::cerr << "Invalid vehicle coupling reference was accepted\n";
        return 1;
    }
    const std::filesystem::path disabledCouplingReferencePath =
        root / "disabled_coupling_reference.bus";
    {
        std::ofstream output(disabledCouplingReferencePath);
        output << "[model]\nmodel.cfg\n[couple_back]\n\nfalse\n";
    }
    const VehicleConfig disabledCouplingReference =
        loadVehicleConfig(disabledCouplingReferencePath, VehicleFileKind::Bus, false);
    const auto disabledCouplingWarning = std::find_if(
        disabledCouplingReference.diagnostics.entries.begin(),
        disabledCouplingReference.diagnostics.entries.end(),
        [](const ConfigurationDiagnostic& diagnostic) {
            return diagnostic.keyword == "couple_back" &&
                   diagnostic.severity == ConfigurationDiagnostic::Severity::Warning &&
                   diagnostic.message.find("disables rear coupling") != std::string::npos;
        });
    if (disabledCouplingReference.diagnostics.hasErrors() ||
        disabledCouplingReference.rearCouplingReference ||
        disabledCouplingWarning == disabledCouplingReference.diagnostics.entries.end()) {
        std::cerr << "Empty disabled rear-coupling reference was not retained as a no-op\n";
        return 1;
    }
    const std::filesystem::path invalidCouplingCharacterPath =
        root / "invalid_coupling_character.bus";
    {
        std::ofstream output(invalidCouplingCharacterPath);
        output << "[model]\nmodel.cfg\n"
                  "[coupling_front_character]\n52.5\n20\n-20\n2\n";
    }
    const VehicleConfig invalidCouplingCharacter =
        loadVehicleConfig(invalidCouplingCharacterPath, VehicleFileKind::Bus, false);
    if (!invalidCouplingCharacter.diagnostics.hasErrors() ||
        invalidCouplingCharacter.frontCouplingCharacter) {
        std::cerr << "Invalid vehicle coupling character was accepted\n";
        return 1;
    }
    const std::filesystem::path zeroResistancePath = root / "zero_roll.bus";
    writeResistanceConfig(zeroResistancePath, "[rollwiderstand]\n0\n");
    const VehicleConfig zeroResistance =
        loadVehicleConfig(zeroResistancePath, VehicleFileKind::Bus, false);
    const std::filesystem::path absentResistancePath = root / "absent_roll.bus";
    writeResistanceConfig(absentResistancePath, "");
    const VehicleConfig absentResistance =
        loadVehicleConfig(absentResistancePath, VehicleFileKind::Bus, false);
    const std::filesystem::path negativeResistancePath = root / "negative_roll.bus";
    writeResistanceConfig(negativeResistancePath, "[rollwiderstand]\n-1\n");
    const VehicleConfig negativeResistance =
        loadVehicleConfig(negativeResistancePath, VehicleFileKind::Bus, false);
    const std::filesystem::path reflectionCameraPath = root / "reflection_cameras.bus";
    writeResistanceConfig(reflectionCameraPath,
                          "[add_camera_reflexion]\n1\n2\n3\n0\n40\n10\n-5\n"
                          "[add_camera_reflexion_static]\n1\n2\n3\n0\n40\n10\n-5\n"
                          "[add_camera_reflexion_2]\n1\n2\n3\n0\n40\n10\n-5\n12\n"
                          "[add_camera_reflexion_2_static]\n1\n2\n3\n0\n40\n10\n-5\n12\n");
    const VehicleConfig reflectionCameras =
        loadVehicleConfig(reflectionCameraPath, VehicleFileKind::Bus, false);
    const std::filesystem::path inactiveRecordsPath = root / "inactive_records.bus";
    writeResistanceConfig(inactiveRecordsPath,
                          "[add_camera_driver]\n1\n2\n3\n0\n40\n10\n-5\n"
                          "[view_schedule]\n0\nSchedule view\n"
                          "[view_schedule]\n2\nSchedule route\n"
                          "[view_ticketselling]\n1\nTicket view\n"
                          "[rot_pnt_long]\n-2.5\n"
                          "[ai_deltaheight]\n0.4\n");
    const VehicleConfig inactiveRecords =
        loadVehicleConfig(inactiveRecordsPath, VehicleFileKind::Bus, false);
    const auto hasIgnoredWarning = [&](const std::string& keyword) {
        return std::any_of(inactiveRecords.diagnostics.entries.begin(),
                           inactiveRecords.diagnostics.entries.end(),
                           [&](const ConfigurationDiagnostic& diagnostic) {
                               return diagnostic.severity == ConfigurationDiagnostic::Severity::Warning &&
                                      diagnostic.keyword == keyword && diagnostic.line > 0 &&
                                      diagnostic.message.find("not ") != std::string::npos;
                           });
    };
    const bool inactiveRecordsReported =
        !inactiveRecords.diagnostics.hasErrors() &&
        inactiveRecords.longitudinalRotationPoint == -2.5 &&
        inactiveRecords.hasAiDeltaHeight && inactiveRecords.aiDeltaHeight == 0.4 &&
        inactiveRecords.scheduleViews.size() == 2 &&
        inactiveRecords.scheduleViews[0].viewIndex == 0 &&
        inactiveRecords.scheduleViews[0].label == "Schedule view" &&
        inactiveRecords.scheduleViews[1].viewIndex == 2 &&
        inactiveRecords.scheduleViews[1].label == "Schedule route" &&
        inactiveRecords.ticketSellingViews.size() == 1 &&
        inactiveRecords.ticketSellingViews[0].viewIndex == 1 &&
        inactiveRecords.ticketSellingViews[0].label == "Ticket view" &&
        !hasIgnoredWarning("view_schedule") && !hasIgnoredWarning("view_ticketselling") &&
        inactiveRecords.longitudinalRotationPoint == -2.5 &&
        !hasIgnoredWarning("rot_pnt_long");
    const std::filesystem::path invalidViewPath = root / "invalid_view.bus";
    writeResistanceConfig(invalidViewPath, "[view_schedule]\n-1\nInvalid view\n");
    const VehicleConfig invalidView =
        loadVehicleConfig(invalidViewPath, VehicleFileKind::Bus, false);
    const bool invalidViewRejected =
        invalidView.diagnostics.hasErrors() && invalidView.scheduleViews.empty();
    const std::filesystem::path markerPath = root / "view_markers.bus";
    writeResistanceConfig(markerPath,
                          "[add_camera_driver]\n1\n2\n3\n0\n40\n10\n-5\n"
                          "[view_schedule]\n\n8: next camera\n"
                          "[add_camera_pax]\n1\n2\n3\n0\n40\n10\n-5\n"
                          "[add_camera_driver]\n4\n5\n6\n0\n40\n10\n-5\n"
                          "[view_ticketselling]\n");
    const VehicleConfig markers = loadVehicleConfig(markerPath, VehicleFileKind::Bus, false);
    const std::filesystem::path invalidMarkerPath = root / "invalid_view_marker.bus";
    writeResistanceConfig(invalidMarkerPath,
                          "[add_camera_pax]\n1\n2\n3\n0\n40\n10\n-5\n"
                          "[view_schedule]\n"
                          "[add_camera_driver]\n1\n2\n3\n0\n40\n10\n-5\n");
    const VehicleConfig invalidMarker =
        loadVehicleConfig(invalidMarkerPath, VehicleFileKind::Bus, false);
    const bool markersParsed =
        !markers.diagnostics.hasErrors() && markers.cameras.size() == 3 &&
        markers.scheduleViews.size() == 1 && markers.scheduleViews[0].viewIndex == 0 &&
        markers.scheduleViews[0].label.empty() && markers.ticketSellingViews.size() == 1 &&
        markers.ticketSellingViews[0].viewIndex == 1 &&
        markers.ticketSellingViews[0].label.empty() && invalidMarker.diagnostics.hasErrors() &&
        invalidMarker.scheduleViews.empty() && invalidMarker.cameras.size() == 2;
    const std::filesystem::path axleLabelsPath = root / "axle_labels.bus";
    std::ofstream axleLabels(axleLabelsPath);
    axleLabels << "[model]\nmodel.cfg\n"
                  "[newachse]\n"
                  "Vorderachse:\n"
                  "Koordinate:\n"
                  "achse_long\n1.5\n"
                  "Breite der Auflagefläche beider Reifen\n"
                  "achse_maxwidth\n2.4\n"
                  "achse_minwidth\n1.8\n"
                  "Raddurchmesser der Räder dieser Achse\n"
                  "achse_raddurchmesser\n1.0\n"
                  "Federkonstante der Federung PRO SEITE in kN/m\n"
                  "achse_feder\n300\n"
                  "Höchstbelastung in kN\n"
                  "achse_maxforce\n80\n"
                  "Dämpferkonstante in kNs/m\n"
                  "achse_daempfer\n20\n"
                  "Inverse Massenträgheit\n"
                  "achse_inertia_inv\n0.0075\n"
                  "Ist diese Achse angetrieben?\n"
                  "achse_antrieb\n1\n"
                  "[newachse]\n"
                  "achse_long\n-1.5\n"
                  "achse_maxwidth\n2.2\n"
                  "achse_minwidth\n1.7\n"
                  "achse_raddurchmesser\n0.9\n"
                  "achse_feder\n300\n"
                  "achse_maxforce\n80\n"
                  "achse_daempfer\n20\n"
                  "achse_antrieb\n0\n";
    axleLabels.close();
    const VehicleConfig axleLabelsConfig =
        loadVehicleConfig(axleLabelsPath, VehicleFileKind::Bus, false);
    const std::filesystem::path ovhConfigPath = root / "ai_car.ovh";
    std::ofstream ovhConfig(ovhConfigPath);
    ovhConfig << "[friendlyname]\nTest\nAI car\nDefault\n"
                 "[model]\nmodel/model.cfg\n";
    ovhConfig.close();
    std::ofstream vehicleModelConfig(root / "model/model.cfg");
    vehicleModelConfig << "[mesh]\ncar.o3d\n";
    vehicleModelConfig.close();
    std::ofstream vehicleMesh(root / "model/car.o3d", std::ios::binary);
    vehicleMesh.close();
    const VehicleConfig ovhVehicle =
        loadVehicleConfig(ovhConfigPath, VehicleFileKind::Vehicle, false);
    const std::filesystem::path ovhModelConfigPath =
        modelConfigurationPathForVehicle(ovhConfigPath);
    openbus::scripting::Vehicle ovhModelVariables;
    const ModelConfig ovhModel = loadVehicleModelConfig(
        ovhModelConfigPath, root / "model", ovhModelVariables);
    const bool ovhModelLoaded =
        !ovhVehicle.diagnostics.hasErrors() && !ovhModel.diagnostics.hasErrors() &&
        ovhModelConfigPath == root / "model/model.cfg" &&
        ovhModel.parts.size() == 1 && ovhModel.parts[0].objPath == root / "model/car.o3d";
    const auto& reflections = reflectionCameras.cameras;
    const bool reflectionCameraKeywordsParsed =
        !reflectionCameras.diagnostics.hasErrors() && reflections.size() == 4 &&
        reflections[0].kind == VehicleCameraKind::Reflexion && reflections[0].followsViewer &&
        reflections[1].kind == VehicleCameraKind::Reflexion && !reflections[1].followsViewer &&
        reflections[2].kind == VehicleCameraKind::Reflexion2 && reflections[2].followsViewer &&
        reflections[3].kind == VehicleCameraKind::Reflexion2 && !reflections[3].followsViewer &&
        reflections[3].pan == 10.0 && reflections[3].tilt == -5.0;
    openbus::probe::removeProbeDirectory(root);

    if (!reflectionCameraKeywordsParsed || !ovhModelLoaded || !inactiveRecordsReported ||
        !invalidViewRejected || !markersParsed) {
        std::cerr << "Reflection camera parsing or OVH vehicle model loading failed\n";
        return 1;
    }
    if (presenceOnlyRegistration.diagnostics.hasErrors() ||
        !presenceOnlyRegistration.registrationAutomatic ||
        !presenceOnlyRegistration.registrationPrefix.empty() ||
        !presenceOnlyRegistration.hasOdometerInitial) {
        std::cerr << "Presence-only automatic registration state is invalid: errors="
                  << presenceOnlyRegistration.diagnostics.hasErrors()
                  << " automatic=" << presenceOnlyRegistration.registrationAutomatic
                  << " prefix='" << presenceOnlyRegistration.registrationPrefix
                  << "' odometer=" << presenceOnlyRegistration.hasOdometerInitial << '\n';
        for (const ConfigurationDiagnostic& diagnostic :
             presenceOnlyRegistration.diagnostics.entries) {
            std::cerr << diagnostic.keyword << ": " << diagnostic.message << '\n';
        }
        return 1;
    }
    if (!userInfoVehicle.diagnostics.entries.empty() ||
        userInfoVehicle.friendlyManufacturer != "Test Manufacturer" ||
        userInfoVehicle.friendlyVehicleName != "Test Bus" ||
        userInfoVehicle.friendlyDefaultPaint != "Blue") {
        std::cerr << "Vehicle [usrinfo] payload was not safely ignored: diagnostics="
                  << userInfoVehicle.diagnostics.entries.size() << " manufacturer='"
                  << userInfoVehicle.friendlyManufacturer << "' vehicle='"
                  << userInfoVehicle.friendlyVehicleName << "' paint='"
                  << userInfoVehicle.friendlyDefaultPaint << '\n';
        for (const ConfigurationDiagnostic& diagnostic : userInfoVehicle.diagnostics.entries) {
            std::cerr << diagnostic.keyword << ": " << diagnostic.message << '\n';
        }
        return 1;
    }
    if (!invalidStepSoundIndexReported) {
        std::cerr << "Out-of-range [next_stepsound] index was not diagnosed\n";
        return 1;
    }
    if (cabinWithoutParent.diagnostics.hasErrors() ||
        !cabinWithoutParent.passengerTicketMoneyPoint.has_value() ||
        !cabinWithoutParent.passengerTicketMoneyPoint->animationParent.empty() ||
        cabinWithoutParent.passengerTicketMoneyPoint->variation !=
            std::array<double, 2>{0.05, -0.05} ||
        !cabinWithoutParent.passengerTicketChangePoint.has_value() ||
        !cabinWithoutParent.passengerTicketChangePoint->animationParent.empty()) {
        std::cerr << "Ticket-sale interaction points without optional animation parents did not parse\n";
        return 1;
    }
    if (axleLabelsConfig.diagnostics.hasErrors() || axleLabelsConfig.axles.size() != 2 ||
        axleLabelsConfig.axles.front().position != 1.5 ||
        axleLabelsConfig.axles.front().maxWidth != 2.4 ||
        axleLabelsConfig.axles.front().driven != true ||
        axleLabelsConfig.axles.front().inverseInertia != 0.0075 ||
        axleLabelsConfig.axles.back().inverseInertia != 0.002) {
        std::cerr << "Descriptive axle labels interfered with numeric axle records\n";
        return 1;
    }
    if (result.diagnostics.hasErrors() || !caseMismatchedScriptConverted ||
        result.friendlyManufacturer != "Mercedes-Benz" ||
        result.friendlyVehicleName != "Citaro E400" ||
        result.friendlyDefaultPaint != "Night blue" ||
        !result.rollingResistanceForceNewtons.has_value() ||
        *result.rollingResistanceForceNewtons != 1250.0 ||
        !zeroResistance.rollingResistanceForceNewtons.has_value() ||
        *zeroResistance.rollingResistanceForceNewtons != 0.0 ||
        absentResistance.rollingResistanceForceNewtons.has_value() ||
        !negativeResistance.diagnostics.hasErrors() ||
        result.description != "Urban service bus.\n\n Electric drivetrain. " ||
        !result.vehicleType.has_value() || *result.vehicleType != 0 ||
        !result.hasBoundingBox ||
        result.boundingBox != std::array<double, 6>{2.4, 12.0, 3.2, 0.1, -0.2, 1.4} ||
        result.soundConfigPath.generic_string() != (root / "sound/player.cfg").generic_string() ||
        result.soundAiConfigPath.generic_string() != (root / "sound/ai.cfg").generic_string() ||
        soundConfigPathForVehicle(result, false) != result.soundConfigPath ||
        soundConfigPathForVehicle(result, true) != result.soundAiConfigPath ||
        soundConfigPathForVehicle(aiSoundFallback, true) != aiSoundFallback.soundConfigPath ||
        !result.hasAiDeltaHeight || result.aiDeltaHeight != 0.35 ||
        placementForVehicle(result, testPlacement, false).position[2] != 3.0 ||
        placementForVehicle(result, testPlacement, true).position[2] != 3.35 ||
        result.pathsConfigPath.generic_string() != (root / "model/paths.cfg").generic_string() ||
        result.passengerCabinConfigPath.generic_string() != (root / "model/cabin.cfg").generic_string() ||
        result.numberConfigPath.generic_string() != (root / "registrations.org").generic_string() ||
        result.registrationListConfigPath.generic_string() !=
            (root / "registration_list.org").generic_string() ||
        !result.registrationAutomatic || result.registrationPrefix != "B-TEST" ||
        !result.registrationFree || !result.hasOdometerInitial ||
        result.odometerInitialYear != 2026 || result.odometerInitialKilometres != 1234.5 ||
        !result.passengerCabinLoaded || !result.driverPosition.has_value() ||
        result.passengerPositions.size() != 1 || result.passengerEntryPathPoints.size() != 1 ||
        result.passengerExitPathPoints.size() != 1 ||
        !result.passengerCabinNoTicketSale || result.passengerTicketSaleMachines.size() != 1 ||
        result.passengerCabinStampers.size() != 1 ||
        result.passengerCabinStampers[0].index != 7 ||
        result.passengerCabinStampers[0].position !=
            std::array<double, 3>{0.57833, 3.90257, 1.757} ||
        result.passengerPathPointToPreviousVehicle != 16 ||
        result.passengerPathPointToNextVehicle != 0 ||
        result.passengerTicketSaleMachines[0].index != 2 ||
        result.passengerTicketSaleMachines[0].position !=
            std::array<double, 3>{0.14959, 6.12376, 1.615} ||
        !result.passengerTicketMoneyPoint.has_value() ||
        result.passengerTicketMoneyPoint->position !=
            std::array<double, 3>{-0.126, 5.747, 1.49} ||
        result.passengerTicketMoneyPoint->variation != std::array<double, 2>{0.05, -0.08} ||
        result.passengerTicketMoneyPoint->animationParent != "fahrertuer" ||
        !result.passengerTicketChangePoint.has_value() ||
        result.passengerTicketChangePoint->position !=
            std::array<double, 3>{-0.216, 5.46375, 1.319} ||
        result.passengerTicketChangePoint->variation != std::array<double, 2>{0.03, 0.03} ||
        result.passengerTicketChangePoint->animationParent != "fahrertuer" ||
        result.passengerPositions[0].interiorLightIndexes != std::array<int, 4>{1, 2, 3, 4} ||
        !result.passengerPathsLoaded || result.passengerPathPoints.size() != 2 ||
        result.passengerPathLinks.size() != 2 ||
        result.passengerPathLinks[0].from != 0 || result.passengerPathLinks[0].to != 1 ||
        result.passengerPathLinks[0].oneWay ||
        result.passengerPathLinks[1].from != 1 || result.passengerPathLinks[1].to != 0 ||
        !result.passengerPathLinks[1].oneWay ||
        result.passengerStepSoundPacks.size() != 2 ||
        result.passengerStepSoundPacks[0].size() != 2 ||
        result.passengerStepSoundPacks[1].size() != 1 ||
        result.passengerPathLinks[0].stepSoundPackIndex != 0 ||
        result.passengerPathLinks[1].stepSoundPackIndex != 1 ||
        result.passengerPathNextStepSound != 1 ||
        result.passengerPathNextRoomHeights.size() != 1 ||
        result.passengerPathNextRoomHeights[0] != 1.85 ||
        result.passengerPathPoints[0].index != 0 ||
        !result.registrationListsLoaded || result.vehicleNumbers.size() != 2 ||
        result.registrationNumbers.size() != 2 || result.selectedRegistrationIndex != 0 ||
        result.selectedVehicleNumber != "BUS-001" ||
        result.selectedRegistration != "BUS-002" ||
        secondRegistration.selectedRegistrationIndex != 1 ||
        secondRegistration.selectedVehicleNumber != "BUS-002" ||
        secondRegistration.selectedRegistration != "BUS-003" ||
        manualSelection.vehicleNumber != "BUS-002" ||
        manualSelection.registration != "BUS-003" ||
        automaticSelection.vehicleNumber != "BUS-002" ||
        automaticSelection.registration.has_value() ||
        freeSelection.vehicleNumber != "CUSTOM-7" ||
        freeSelection.registration != "CUSTOM-PLATE" ||
        vehicleCameraArrayIndexForDriverView(cameraLayout, 0) != 1 ||
        vehicleCameraArrayIndexForDriverView(cameraLayout, 1) != 3 ||
        vehicleCameraArrayIndexForDriverView(cameraLayout, 2).has_value() ||
        vehicleCameraArrayIndexForDriverView(cameraLayout, -1).has_value()) {
        std::cerr << "BUS metadata records were not retained\n";
        return 1;
    }
    const auto blinkOn = result.constants.find("lights_blinkertime_on");
    const auto blinkOff = result.constants.find("lights_blinkertime_off");
    if (blinkOn == result.constants.end() || blinkOn->second != 0.6F ||
        blinkOff == result.constants.end() || blinkOff->second != 0.4F) {
        std::cerr << "BOM-prefixed constant file did not retain its first constant\n";
        return 1;
    }
    const std::filesystem::path oversizedConstantRoot =
        openbus::probe::makeProbeDirectory("openbus_vehicle_constant_range_probe");
    std::filesystem::create_directories(oversizedConstantRoot);
    const std::filesystem::path oversizedConstantsPath =
        oversizedConstantRoot / "oversized_constfile.txt";
    {
        std::ofstream output(oversizedConstantsPath);
        output << "[const]\nRHLib_infinity\n400000000000000000000000000000000000000\n"
                  "[const]\nnegative_limit\n-400000000000000000000000000000000000000\n";
    }
    const std::filesystem::path oversizedConstantConfigPath =
        oversizedConstantRoot / "oversized_constant.bus";
    {
        std::ofstream output(oversizedConstantConfigPath);
        output << "[model]\nmodel.cfg\n[constfile]\n1\noversized_constfile.txt\n";
    }
    const VehicleConfig oversizedConstants =
        loadVehicleConfig(oversizedConstantConfigPath, VehicleFileKind::Bus, false);
    const auto infinityConstant = oversizedConstants.constants.find("rhlib_infinity");
    const auto negativeLimitConstant = oversizedConstants.constants.find("negative_limit");
    const std::size_t saturatedConstantWarnings = static_cast<std::size_t>(std::count_if(
        oversizedConstants.diagnostics.entries.begin(), oversizedConstants.diagnostics.entries.end(),
        [](const ConfigurationDiagnostic& diagnostic) {
            return diagnostic.keyword == "const" &&
                   diagnostic.severity == ConfigurationDiagnostic::Severity::Warning &&
                   diagnostic.message.find("saturated") != std::string::npos;
        }));
    openbus::probe::removeProbeDirectory(oversizedConstantRoot);
    if (oversizedConstants.diagnostics.hasErrors() ||
        infinityConstant == oversizedConstants.constants.end() ||
        infinityConstant->second != std::numeric_limits<float>::max() ||
        negativeLimitConstant == oversizedConstants.constants.end() ||
        negativeLimitConstant->second != -std::numeric_limits<float>::max() ||
        saturatedConstantWarnings != 2) {
        std::cerr << "Out-of-range constants were not saturated with diagnostics: errors="
                  << oversizedConstants.diagnostics.hasErrors() << " infinity="
                  << (infinityConstant == oversizedConstants.constants.end()
                          ? 0.0F
                          : infinityConstant->second)
                  << " negative="
                  << (negativeLimitConstant == oversizedConstants.constants.end()
                          ? 0.0F
                          : negativeLimitConstant->second)
                  << " saturated_warnings=" << saturatedConstantWarnings << '\n';
        for (const ConfigurationDiagnostic& diagnostic : oversizedConstants.diagnostics.entries) {
            std::cerr << diagnostic.keyword << ": " << diagnostic.message << '\n';
        }
        return 1;
    }
    const std::vector<PassengerPathPoint> cabinPoints = {
        {10, {0.0, 0.0, 0.0}}, {20, {1.0, 0.0, 0.0}}, {30, {2.0, 0.0, 0.0}}};
    const std::vector<PassengerPathLink> cabinLinks = {
        {10, 20, true}, {20, 30, false}};
    if (passengerPathRoute(cabinPoints, cabinLinks, 10, 30) !=
            std::vector<int>{10, 20, 30} ||
        !passengerPathRoute(cabinPoints, cabinLinks, 30, 10).empty() ||
        passengerPathRoute(cabinPoints, cabinLinks, 20, 20) != std::vector<int>{20}) {
        std::cerr << "Passenger cabin path routing did not preserve link direction\n";
        return 1;
    }
    VehicleConfig multiDoorCabin;
    multiDoorCabin.passengerPositions = {
        {{1.0, 0.0, 0.0}}, {{0.0, 0.0, 0.0}}};
    multiDoorCabin.passengerPathPoints = cabinPoints;
    multiDoorCabin.passengerPathLinks = cabinLinks;
    multiDoorCabin.passengerExitPathPoints = {10, 30};
    if (passengerExitDoorForSeat(multiDoorCabin, 0, 8) != 1 ||
        passengerExitDoorForSeat(multiDoorCabin, 1, 8) != 0 ||
        passengerExitDoorForSeat(multiDoorCabin, 0, 1) != 0 ||
        passengerExitDoorForSeat(multiDoorCabin, 0, 0)) {
        std::cerr << "Passenger exit selection ignored directed paths or supported door limits\n";
        return 1;
    }
    multiDoorCabin.passengerPathLinks.clear();
    multiDoorCabin.passengerPositions[0].position[0] = 1.8;
    if (passengerExitDoorForSeat(multiDoorCabin, 0, 8) != 1) {
        std::cerr << "Passenger exit selection did not fall back to the nearest door\n";
        return 1;
    }
    multiDoorCabin.passengerPathPoints.clear();
    if (passengerExitDoorForSeat(multiDoorCabin, 0, 8) != 0) {
        std::cerr << "Passenger exit selection did not use the first unresolved door\n";
        return 1;
    }
    const std::vector<std::array<double, 3>> travelPath = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {3.0, 0.0, 0.0}};
    const std::vector<std::optional<std::size_t>> travelPathLinks = {std::nullopt, 4};
    const auto travelProfile = passengerPathLinkProgressProfile(travelPath, travelPathLinks);
    if (travelProfile.size() != 2 || std::abs(travelProfile[0].first - (1.0 / 3.0)) > 1.0e-9 ||
        travelProfile[0].second || travelProfile[1].first != 1.0 ||
        travelProfile[1].second != 4 ||
        passengerPathLinkAtProgress(travelPath, travelPathLinks, 0.2) ||
        passengerPathLinkAtProgress(travelPath, travelPathLinks, 0.5) != 4 ||
        passengerPathLinkAtProgress(travelPath, travelPathLinks, 1.5) != 4 ||
        passengerPathLinkAtProgress(travelPath, {std::nullopt}, 0.5)) {
        std::cerr << "Passenger path progress did not identify the active cabin pathlink\n";
        return 1;
    }
    return 0;
}
