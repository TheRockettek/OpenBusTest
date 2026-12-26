#include "core/Logger.h"
#include "input/MouseInteraction.h"
#include "scripting/ScriptRuntime.h"
#include "input/VehicleInputBindings.h"
#include "osc/OscConverter.h"
#include "ProbeTempDirectory.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <random>
#include <string>
#include <tuple>

namespace {

bool selectBackend(const char* backend) {
#ifdef _WIN32
    return _putenv_s("OPENBUS_SCRIPT_BACKEND", backend) == 0;
#else
    return setenv("OPENBUS_SCRIPT_BACKEND", backend, 1) == 0;
#endif
}

bool checkHofMacros(const VehicleConfig& configuration, const char* backend) {
    if (!selectBackend(backend)) {
        return false;
    }
    openbus::scripting::Vehicle local;
    local.setString("hof_file", (configuration.sourcePath.parent_path() / "fixture.hof").string());
    SimulationState simulation;
    ScriptRuntime runtime(configuration, local, simulation);
    runtime.invokeEntryPoint("trigger_hof_lookups");
    const bool passed =
        runtime.errors().empty() && local.get("terminus_index_result") == 1.0F &&
        local.get("terminus_index_sentinel") == 1000.0F &&
        local.get("terminus_code_result") == 42.0F &&
        local.get("terminus_code_sentinel") == 1041.0F &&
        local.getString("terminus_string_result") == "Hauptbahnhof" &&
        local.get("busstop_index_result") == 1.0F && local.get("busstop_index_sentinel") == 1.0F &&
        local.getString("busstop_string_result") == "Airport" &&
        local.get("route_index_result") == 0.0F && local.get("route_index_sentinel") == 1000.0F &&
        local.get("route_terminus_result") == 7.0F && local.get("route_count_result") == 2.0F &&
        local.getString("route_stop_result") == "STOP_B" &&
        local.getString("global_string_result") == "City Transport";
    if (!passed) {
        std::cerr << backend << ": HOF system macro lookups returned unexpected data\n";
        return false;
    }
    const auto& hof = runtime.hofData();
    if (hof.routes.size() != 1 || hof.routes.front().code != "1001" ||
        hof.routes.front().line != "100" || hof.routes.front().name != "Route A" ||
        hof.routes.front().busstopIdents != std::vector<std::string>{"STOP_A", "STOP_B"}) {
        std::cerr << backend << ": timetable catalog lost HOF route metadata\n";
        return false;
    }
    local.setString("number", "1001");
    local.set("random_seed", 42.0F);
    runtime.invokeEntryPoint("trigger_random_seed");
    const float firstFleetValue = local.get("random_result");
    runtime.invokeEntryPoint("trigger_random_seed");
    const float repeatedFleetValue = local.get("random_result");
    local.setString("number", "1002");
    runtime.invokeEntryPoint("trigger_random_seed");
    const bool randomPassed = firstFleetValue == repeatedFleetValue &&
                              std::isfinite(firstFleetValue) &&
                              firstFleetValue != local.get("random_result");
    if (!randomPassed) {
        std::cerr << backend << ": seeded random value did not vary consistently by fleet number\n";
    }
    return randomPassed;
}

bool check(const VehicleConfig& configuration, const char* backend) {
    if (!selectBackend(backend)) {
        return false;
    }
    openbus::scripting::Vehicle local;
    SimulationState simulation;
    auto& system = simulation.sharedVariables();
    system.updateFrame(0.125F, 10.0F, 100.0F, 200.0F);
    system.set("ticket_value_2", 7.5F);
    system.setString("ticket_name_2", "Network Day Pass");
    system.set("cash_coin_value_1", 0.05F);
    local.set("ticket_value_0", 2.5F);
    local.set("ticket_value_1", std::numeric_limits<float>::infinity());
    local.setString("ticket_name_0", "Single Ride");
    local.set("cash_coin_value_0", 2.5F);
    local.set("cash_coin_value_2", std::numeric_limits<float>::infinity());
    local.set("human_count_on_seat_2", 1.0F);
    local.set("human_count_on_path_link_7", 3.0F);
    local.set("tt_busstop_count", 2.0F);
    local.set("tt_busstop_index", 1.0F);
    local.set("tt_terminus_index", 1.0F);
    local.set("tt_delay", -1.3F);
    local.set("tt_busstop_arr_7", 12345.0F);
    local.set("tt_busstop_dep_7", 23456.0F);
    local.setString("tt_busstop_name_0", "Central Station");
    local.setString("tt_busstop_name_1", "Market Street");
    local.setString("tt_line_string", "42");
    local.setString("tt_busstop_name", "Central Station");
    ScriptRuntime runtime(configuration, local, simulation);
    system.configureSimulationClock(2024, 12, 31, 86399.0);
    system.setPaused(true);
    runtime.invokeEntryPoint("trigger_system_environment");
    if (local.getString("string_store_first") != "Stack preserved" ||
        local.getString("string_store_second") != "Stack preserved") {
        std::cerr << backend << ": string stores did not preserve the stack value\n";
        return false;
    }
    if (local.get("environment_dayofyear") != 366.0F) {
        std::cerr << backend << ": leap-year day was not published to scripts\n";
        return false;
    }
    if (local.get("environment_pause") != 1.0F) {
        std::cerr << backend << ": paused state was not published to scripts\n";
        return false;
    }
    system.setPaused(false);
    system.updateSimulationClock(1.0);
    runtime.invokeEntryPoint("trigger_system_environment");
    if (local.get("environment_dayofyear") != 1.0F || local.get("environment_pause") != 0.0F) {
        std::cerr << backend << ": new-year day or resumed state was not published to scripts\n";
        return false;
    }
    auto configuredWeather = system.weather();
    configuredWeather.brightness = 0.25;
    system.setWeather(configuredWeather);
    for (const auto& [type, rate, available] :
         {std::tuple{1, 0.75, true}, std::tuple{2, 0.25, false}, std::tuple{0, 0.125, true}}) {
        system.setWeather(type, rate, 18.5, 6.25);
        system.setAutoClutch(true);
        system.setSunAltitude(-12.5);
        system.setSoundAvailable(available);
        local.updateEnvironment(system);
        runtime.invokeEntryPoint("trigger_system_environment");
        if (local.get("environment_preciptype") != static_cast<float>(type) ||
            local.get("environment_preciprate") != static_cast<float>(rate) ||
            local.get("local_preciptype") != static_cast<float>(type) ||
            local.get("local_preciprate") != static_cast<float>(type == 0 ? 0.0 : rate) ||
            local.get("environment_temperature") != 18.5F ||
            local.get("environment_abshum") != 6.25F ||
            local.get("environment_autoclutch") != 1.0F ||
            local.get("environment_sunalt") != -12.5F || local.get("local_brightness") != 0.25F ||
            local.get("environment_nosound") != (available ? 0.0F : 1.0F)) {
            std::cerr << backend << ": environment system variables were not published\n";
            return false;
        }
    }
    runtime.invokeEntryPoint("trigger_passenger_ticketing");
    if (local.get("ticket_value_result") != 2.5F ||
        local.getString("ticket_name_result") != "Single Ride" ||
        local.get("shared_ticket_value_result") != 7.5F ||
        local.getString("shared_ticket_name_result") != "Network Day Pass" ||
        std::abs(local.get("cash_dispensed_total") - 2.55F) > 1.0e-5F ||
        local.get("cash_last_coin_value") != 0.05F ||
        local.get("cash_dispensed_coin_count") != 2.0F ||
        local.get("cash_last_coin_index") != 1.0F ||
        local.get("cash_coin_dispensed_count_0") != 1.0F ||
        local.get("cash_coin_dispensed_count_1") != 1.0F || local.get("seat_human_count") != 1.0F ||
        local.get("path_link_human_count") != 3.0F ||
        local.get("invalid_path_link_human_count") != 0.0F ||
        local.get("invalid_path_link_sentinel") != 123.0F ||
        local.getString("timetable_line_result") != "42" ||
        local.getString("timetable_destination_result") != "Market Street" ||
        !local.getString("invalid_timetable_stop_result").empty() ||
        local.get("nonfinite_ticket_value_result") != 0.0F ||
        local.get("invalid_ticket_value_result") != 0.0F ||
        !local.getString("invalid_ticket_name_result").empty()) {
        std::cerr << backend << ": ticket, timetable macro or change-coin state mismatch"
                  << " sharedTicket=" << local.get("shared_ticket_value_result")
                  << " sharedName=" << local.getString("shared_ticket_name_result")
                  << " cash=" << local.get("cash_dispensed_total")
                  << " lastCoin=" << local.get("cash_last_coin_value")
                  << " coinCount=" << local.get("cash_dispensed_coin_count")
                  << " lastIndex=" << local.get("cash_last_coin_index")
                  << " coin0=" << local.get("cash_coin_dispensed_count_0")
                  << " coin1=" << local.get("cash_coin_dispensed_count_1") << '\n';
        return false;
    }
    local.setString("lookup_ident", "fixture-stop");
    for (int attempt = 0; attempt < 2; ++attempt) {
        runtime.invokeEntryPoint("trigger_placeholder_stack");
        for (const char* name :
             {"tt_terminus", "tt_count", "tt_index", "tt_delay", "tt_arrival", "tt_departure"}) {
            const std::string_view macroName(name);
            const float expected = macroName == "tt_terminus"  ? 1.0F
                                   : macroName == "tt_count"   ? 2.0F
                                   : macroName == "tt_index"   ? 1.0F
                                   : macroName == "tt_delay"   ? -1.3F
                                   : macroName == "tt_arrival" ? 12345.0F
                                                               : 23456.0F;
            const float expectedSentinel = macroName == "tt_terminus"  ? 124.0F
                                           : macroName == "tt_count"   ? 125.0F
                                           : macroName == "tt_index"   ? 124.0F
                                           : macroName == "tt_delay"   ? 121.7F
                                           : macroName == "tt_arrival" ? 12468.0F
                                                                       : 23579.0F;
            if (local.get(std::string(name) + "_result") != expected ||
                local.get(std::string(name) + "_sentinel") != expectedSentinel) {
                std::cerr << backend << ": timetable macro result or stack mismatch: " << name
                          << '\n';
                return false;
            }
        }
        for (const char* name : {"terminus_code", "route_terminus", "route_count", "height"}) {
            if (local.get(std::string(name) + "_result") != 0.0F ||
                local.get(std::string(name) + "_sentinel") != 123.0F) {
                std::cerr << backend << ": numeric placeholder corrupted stack: " << name << '\n';
                return false;
            }
        }
        for (const char* name : {"terminus_index", "route_index"}) {
            if (local.get(std::string(name) + "_result") != -1.0F ||
                local.get(std::string(name) + "_sentinel") != 122.0F) {
                std::cerr << backend << ": index placeholder corrupted stack: " << name << '\n';
                return false;
            }
        }
        for (const char* name :
             {"terminus_string", "busstop_string", "route_stop", "depot_string"}) {
            if (local.get(std::string(name) + "_length") != 0.0F ||
                local.get(std::string(name) + "_sentinel") != 123.0F ||
                local.getString(std::string(name) + "_combined") != "fixture-stop") {
                std::cerr << backend << ": string placeholder corrupted stack: " << name
                          << " length=" << local.get(std::string(name) + "_length") << " combined='"
                          << local.getString(std::string(name) + "_combined")
                          << "' numeric-sentinel=" << local.get(std::string(name) + "_sentinel")
                          << '\n';
                return false;
            }
        }
        const float seedLimit = std::ldexp(1.0F, std::numeric_limits<unsigned int>::digits);
        for (const float seed : {0.0F, 42.0F, 42.75F, -0.5F, std::nextafter(seedLimit, 0.0F)}) {
            local.set("random_seed", seed);
            runtime.invokeEntryPoint("trigger_random_seed");
            std::minstd_rand expected(static_cast<unsigned int>(std::trunc(seed)));
            const float expectedValue =
                static_cast<float>(expected()) / static_cast<float>(std::minstd_rand::max());
            if (local.get("random_result") != expectedValue ||
                local.get("random_sentinel") != 123.0F + expectedValue) {
                std::cerr << backend << ": deterministic random seed or stack mismatch\n";
                return false;
            }
        }
        for (const float seed : {-1.0F, seedLimit, std::numeric_limits<float>::infinity(),
                                 std::numeric_limits<float>::quiet_NaN()}) {
            local.set("random_seed", seed);
            runtime.invokeEntryPoint("trigger_random_seed");
            if (local.get("random_result") != 0.0F || local.get("random_sentinel") != 123.0F) {
                std::cerr << backend << ": invalid random seed was not rejected\n";
                return false;
            }
        }
        if (local.get("busstop_result") != -1.0F || local.get("busstop_sentinel") != 122.0F ||
            !local.getString("busstop_remaining").empty()) {
            std::cerr << backend << ": bus-stop lookup consumed the wrong stack\n";
            return false;
        }
    }
    bool previous = false;
    constexpr std::array<bool, 5> states = {false, true, true, false, false};
    for (bool pressed : states) {
        const bool changed = pressed != previous;
        if (openbus::input::shouldDispatchKeyBinding(0, pressed, previous)) {
            runtime.invokeKeyBinding("edge", pressed);
        }
        if (openbus::input::shouldDispatchKeyBinding(openbus::input::kBindingHeld, pressed,
                                                     previous)) {
            runtime.invokeKeyBinding("held", pressed, changed);
        }
        previous = pressed;
    }
    if (local.get("edge_press") != 1 || local.get("edge_release") != 1 ||
        local.get("held_press") != 2 || local.get("held_release") != 3 ||
        local.get("key_time") != 0.125F || local.get("key_mouse") != 0) {
        std::cerr << backend << ": edge/held delivery or current input values mismatch\n";
        return false;
    }

    openbus::input::MouseInteraction mouse;
    const auto press = [&runtime](const std::string& event) {
        if (runtime.hasScriptEntryPoint("trigger_" + event)) {
            runtime.invokeMouseEvent(event);
        }
    };
    const auto release = [&runtime](const std::string& event) {
        runtime.invokeMouseRelease(event);
    };
    const auto drag = [&runtime](const std::string& event, double dx, double dy, double x,
                                 double y) { runtime.invokeMouseDrag(event, dx, dy, x, y); };
    runtime.invokeMouseEvent("conditional");
    if (local.get("condition_true") != 5 || local.get("condition_false") != 0 ||
        local.get("condition_folded") != 3 || local.get("condition_negated") != 0 ||
        local.get("condition_macro") != 7) {
        std::cerr << backend << ": conditionals must inspect, not consume, the float stack\n";
        return false;
    }
    mouse.press("bus_doorfront0", 40, 60, press, release);
    mouse.cancel(release);
    if (local.get("front_door_request") != 0) {
        std::cerr << backend << ": front door must remain interlocked before brake activation\n";
        return false;
    }
    const auto errorsBeforeBrake = runtime.errors().size();
    mouse.press("bus_20h-switch", 40, 60, press, release);
    mouse.update(true, true, 40, 60, drag, release);
    mouse.cancel(release);
    if (local.get("door_20h_sw") != 1 || local.get("brake_press_count") != 1 ||
        runtime.errors().size() != errorsBeforeBrake) {
        std::cerr << backend
                  << ": hyphenated brake click must toggle once without optional handlers\n";
        return false;
    }
    if (!runtime.hasScriptEntryPoint("trigger_bus_20h-switch") ||
        !runtime.hasScriptEntryPoint("TRIGGER_BUS_20H-SWITCH") ||
        !runtime.hasScriptEntryPoint("trigger_bus_20h_switch") ||
        runtime.hasScriptEntryPoint("trigger_missing-switch")) {
        std::cerr << backend << ": authored and normalized entry-point lookups disagree\n";
        return false;
    }
    mouse.press("bus_doorfront0", 40, 60, press, release);
    if (local.get("front_door_request") != 1) {
        std::cerr << backend << ": brake activation must allow the front-door request\n";
        return false;
    }
    mouse.cancel(release);
    mouse.press("bus_20h-switch", 40, 60, press, release);
    mouse.cancel(release);
    if (local.get("door_20h_sw") != 0 || local.get("brake_press_count") != 2) {
        std::cerr << backend << ": second brake click must toggle off\n";
        return false;
    }
    mouse.press("dragonly", 40, 60, press, release);
    mouse.update(true, true, 40, 55, drag, release);
    if (local.get("dragonly_count") != 1 || local.get("dragonly_y") != -5) {
        std::cerr
            << backend
            << ": captured drag-only mouse event must dispatch _drag without a base trigger\n";
        return false;
    }
    mouse.cancel(release);
    mouse.press("control", 100, 200, press, release);
    mouse.update(true, true, 100, 200, drag, release);
    mouse.update(true, true, 100, 200, drag, release);
    if (local.get("press_count") != 1 || local.get("drag_count") != 2 ||
        local.get("drag_dx") != 0 || local.get("drag_dy") != 0 ||
        local.get("drag_time") != 0.125F) {
        std::cerr << backend << ": stationary holding must dispatch zero-motion _drag\n";
        return false;
    }
    mouse.update(true, true, 103, 198, drag, release);
    if (local.get("drag_count") != 3 || local.get("drag_dx") != 3 || local.get("drag_dy") != -2 ||
        system.get("mouse_x") != 0 || system.get("mouse_y") != 0 ||
        system.get("mouse_cursor_x") != 100 || local.get("mouse_cursor_x") != 103 ||
        local.get("mouse_cursor_y") != 198) {
        std::cerr << backend << ": drag direction, cursor separation or scoped motion mismatch\n";
        return false;
    }
    mouse.update(true, false, 900, 700, drag, release);
    mouse.update(true, false, 900, 700, drag, release);
    if (local.get("release_count") != 1 || local.get("drag_count") != 3 ||
        local.get("release_mouse") != 0) {
        std::cerr << backend << ": capture must release once, including outside its mesh\n";
        return false;
    }
    mouse.press("control", 10, 20, press, release);
    mouse.update(false, true, 10, 20, drag, release);
    mouse.update(false, true, 10, 20, drag, release);
    mouse.press("control", 10, 20, press, release);
    mouse.press("control", 10, 20, press, release);
    mouse.cancel(release);
    mouse.cancel(release);
    if (local.get("press_count") != 4 || local.get("release_count") != 4 ||
        local.get("drag_count") != 3) {
        std::cerr << backend << ": mode switch/replaced capture cancellation mismatch\n";
        return false;
    }
    // Missing optional handlers and script failures must not leak motion either.
    system.set("mouse_x", 7);
    system.set("mouse_y", 8);
    runtime.invokeMouseDrag("missing", 1, 2, 3, 4);
    if (system.get("mouse_x") != 7 || system.get("mouse_y") != 8) {
        return false;
    }
    if (std::string(backend) == "lua") {
        const auto errors = runtime.errors().size();
        runtime.invokeMouseDrag("failed", 1, 2, 3, 4);
        if (runtime.errors().size() != errors + 1 || system.get("mouse_x") != 7 ||
            system.get("mouse_y") != 8) {
            std::cerr << "Lua error did not restore handler-scoped motion\n";
            return false;
        }
    } else if (!runtime.valid()) {
        return false;
    }
    return true;
}

bool checkSceneryPlaceholders(const VehicleConfig& configuration, const char* backend) {
    if (!selectBackend(backend)) {
        return false;
    }
    openbus::scripting::SceneryObject local;
    SimulationState simulation;
    local.setString("lookup_ident", "fixture-stop");
    ScriptRuntime runtime(configuration, local, simulation);
    for (int attempt = 0; attempt < 2; ++attempt) {
        runtime.invokeEntryPoint("trigger_arrival_placeholders");
        if (!runtime.errors().empty() || local.get("arrival_time_result") != 0.0F ||
            local.get("arrival_time_sentinel") != 123.0F) {
            std::cerr << backend << ": arrival time placeholder corrupted stack\n";
            return false;
        }
        for (const char* name : {"arrival_line", "arrival_terminus"}) {
            if (local.get(std::string(name) + "_length") != 0.0F ||
                local.get(std::string(name) + "_sentinel") != 123.0F ||
                local.getString(std::string(name) + "_combined") != "fixture-stop") {
                std::cerr << backend << ": arrival string placeholder corrupted stack: " << name
                          << " length=" << local.get(std::string(name) + "_length") << " combined='"
                          << local.getString(std::string(name) + "_combined")
                          << "' numeric-sentinel=" << local.get(std::string(name) + "_sentinel")
                          << '\n';
                return false;
            }
        }
    }
    local.set("openbus_arrival_board_attached", 1.0F);
    local.set("openbus_arrival_count", 2.0F);
    local.setString("openbus_arrival_line_0", "42");
    local.setString("openbus_arrival_terminus_0", "Market Street");
    local.set("openbus_arrival_seconds_0", 48.5F);
    local.setString("openbus_arrival_line_1", "17");
    local.setString("openbus_arrival_terminus_1", "Harbor");
    local.set("openbus_arrival_seconds_1", 96.25F);
    runtime.invokeEntryPoint("trigger_arrival_provider");
    if (!runtime.errors().empty() || local.get("arrival_provider_time_result") != 96.25F ||
        local.get("arrival_provider_time_sentinel") != 219.25F ||
        local.get("arrival_provider_missing_time") != 0.0F ||
        local.get("arrival_provider_missing_time_sentinel") != 123.0F ||
        local.get("arrival_provider_line_sentinel") != 123.0F ||
        local.get("arrival_provider_terminus_sentinel") != 123.0F ||
        local.getString("arrival_provider_line") != "42" ||
        local.getString("arrival_provider_terminus") != "Harbor" ||
        !local.getString("arrival_provider_missing_line").empty()) {
        std::cerr << backend << ": arrival-board provider result or stack mismatch\n";
        return false;
    }
    const std::size_t errorsBeforeOutOfKindMacro = runtime.errors().size();
    runtime.invokeEntryPoint("trigger_out_of_kind_macro");
    if (runtime.errors().size() != errorsBeforeOutOfKindMacro + 1 ||
        local.get("out_of_kind_followup") != 0.0F) {
        std::cerr << backend << ": out-of-kind macro did not fail the script entry point\n";
        return false;
    }
    return true;
}

bool checkHeightProvider(const VehicleConfig& configuration, const char* backend) {
    if (!selectBackend(backend)) {
        return false;
    }
    openbus::scripting::Vehicle local;
    SimulationState simulation;
    std::array<float, 3> receivedPoint = {};
    bool providerCalled = false;
    ScriptRuntime runtime(
        configuration, local, simulation, {},
        [&receivedPoint, &providerCalled](float x, float y, float z) -> std::optional<float> {
            receivedPoint = {x, y, z};
            providerCalled = true;
            return x + 10.0F * y + 100.0F * z;
        });
    runtime.invokeEntryPoint("trigger_height_provider");
    const bool passed = providerCalled && receivedPoint == std::array<float, 3>{1.0F, 2.0F, 3.0F} &&
                        runtime.errors().empty() && local.get("height_provider_result") == 321.0F &&
                        local.get("height_provider_sentinel") == 444.0F;
    if (!passed) {
        std::cerr << backend << ": ground-height provider mismatch called=" << providerCalled
                  << " point=" << receivedPoint[0] << ',' << receivedPoint[1] << ','
                  << receivedPoint[2] << " result=" << local.get("height_provider_result")
                  << " sentinel=" << local.get("height_provider_sentinel")
                  << " errors=" << runtime.errors().size() << '\n';
    }
    return passed;
}

bool checkSystemTriggers(const VehicleConfig& configuration, const char* backend) {
    if (!selectBackend(backend)) {
        return false;
    }
    openbus::scripting::Vehicle local;
    SimulationState simulation;
    ScriptRuntime runtime(configuration, local, simulation);
    runtime.invokeSystemTrigger("collision");
    runtime.invokeSystemTrigger("int_haltewunsch");
    runtime.invokeSystemTrigger("RAILBOND_3");
    runtime.invokeSystemTrigger("AI_SCHEDULED_SETTARGET");
    runtime.invokeSystemTrigger("ai_scheduled_setbusstop");
    const float repairDuration = runtime.invokeSystemTrigger("malfunction_gettime");
    runtime.invokeSystemTrigger("malfunction_reset");
    runtime.invokeSystemTrigger("veh_tank");
    const bool passed = runtime.errors().empty() && repairDuration == 12.5F &&
                        local.get("trigger_collision_count") == 1.0F &&
                        local.get("trigger_int_haltewunsch_count") == 1.0F &&
                        local.get("trigger_railbond_count") == 1.0F &&
                        local.get("trigger_ai_target_count") == 1.0F &&
                        local.get("trigger_ai_busstop_count") == 1.0F &&
                        local.get("repair_duration") == 12.5F &&
                        local.get("trigger_malfunction_reset_count") == 1.0F &&
                        local.get("trigger_veh_tank_count") == 1.0F;
    if (!passed) {
        std::cerr << backend << ": system trigger dispatch or return-stack mismatch\n";
    }
    return passed;
}

bool checkScriptPrecedence(const VehicleConfig& configuration, const char* backend) {
    if (!selectBackend(backend)) {
        return false;
    }
    openbus::scripting::Vehicle local;
    SimulationState simulation;
    ScriptRuntime runtime(configuration, local, simulation);
    runtime.invokeEntryPoint("trigger_precedence");
    const bool passed = runtime.errors().empty() && local.get("precedence_value") == 2.0F;
    if (!passed) {
        std::cerr << backend << ": later script did not override an earlier entry point\n";
    }
    return passed;
}

bool checkAuthoredWeatherSystems(const VehicleConfig& configuration, const char* backend) {
    if (!selectBackend(backend)) {
        return false;
    }
    SimulationState simulation;
    auto& system = simulation.sharedVariables();
    system.setWeather(1, 0.5, 5.0, 6.0);
    system.updateFrame(1.0F, 0.0F, 0.0F, 0.0F);
    openbus::scripting::Vehicle first;
    openbus::scripting::Vehicle second;
    first.updateEnvironment(system);
    second.updateEnvironment(system);
    ScriptRuntime firstRuntime(configuration, first, simulation);
    ScriptRuntime secondRuntime(configuration, second, simulation);
    firstRuntime.initialize();
    secondRuntime.initialize();
    first.set("heater_power", 2.0F);
    firstRuntime.update(false);
    secondRuntime.update(false);
    if (!firstRuntime.errors().empty() || !secondRuntime.errors().empty() ||
        first.get("cabinair_temp") != 7.0F || second.get("cabinair_temp") != 5.0F ||
        first.get("rain_window_norm_wetness") != 0.5F ||
        second.get("rain_window_norm_wetness") != 0.5F) {
        std::cerr << backend << ": authored cabin or rain script did not update independently\n";
        return false;
    }
    system.updateFrame(0.0F, 1.0F, 0.0F, 0.0F);
    firstRuntime.update(false);
    if (first.get("cabinair_temp") != 7.0F || first.get("rain_window_norm_wetness") != 0.5F) {
        std::cerr << backend << ": authored weather script advanced with zero timegap\n";
        return false;
    }
    first.set("heater_power", 0.0F);
    system.setWeather(1, 0.5, 25.0, 6.0);
    system.updateFrame(1.0F, 2.0F, 0.0F, 0.0F);
    first.updateEnvironment(system);
    firstRuntime.update(false);
    if (first.get("cabinair_temp") != 7.0F) {
        std::cerr << backend
                  << ": authored cabin script was also advanced by the scriptless fallback\n";
        return false;
    }
    first.set("rain_window_norm_wetness", 0.5F);
    system.setWeather(0, 0.75, 5.0, 6.0);
    system.updateFrame(1.0F, 2.0F, 0.0F, 0.0F);
    first.updateEnvironment(system);
    second.updateEnvironment(system);
    first.set("wiper_power", 0.25F);
    firstRuntime.update(false);
    secondRuntime.update(false);
    if (first.get("rain_window_norm_wetness") != 0.25F ||
        second.get("rain_window_norm_wetness") != 0.5F || first.get("preciprate") != 0.0F ||
        second.get("preciprate") != 0.0F || system.get("preciprate") != 0.75F) {
        std::cerr << backend << ": clear weather caused rain or wiper state leaked\n";
        return false;
    }
    openbus::scripting::Vehicle dryVehicle;
    dryVehicle.updateEnvironment(system);
    ScriptRuntime dryRuntime(configuration, dryVehicle, simulation);
    dryRuntime.initialize();
    dryRuntime.update(false);
    if (dryVehicle.get("preciprate") != 0.0F ||
        dryVehicle.get("rain_window_norm_wetness") != 0.0F) {
        std::cerr << backend << ": clear weather created wetness from a dry start\n";
        return false;
    }
    first.set("rain_window_front_wetness", 0.4F);
    first.set("rain_window_wiped_wetness", 0.6F);
    first.set("cockpit_wischer_drehschalter_mode", 2.0F);
    first.set("wiperrun", 0.0F);
    first.set("wiperrunning", 0.0F);
    system.setWeather(1, 0.75, 25.0, 6.0);
    system.updateFrame(1.0F, 3.0F, 0.0F, 0.0F);
    first.updateEnvironment(system);
    firstRuntime.update(false);
    if (first.get("rain_window_norm_wetness") != 0.75F ||
        first.get("rain_window_front_wetness") != 0.4F ||
        first.get("rain_window_wiped_wetness") != 0.6F || first.get("wiperrunning") != 0.0F) {
        std::cerr << backend
                  << ": authored wetness update was overridden by scriptless wiper fallback\n";
        return false;
    }
    return firstRuntime.errors().empty() && secondRuntime.errors().empty() &&
           dryRuntime.errors().empty();
}

bool checkScriptlessWeatherFallback() {
    VehicleConfig configuration;
    SimulationState simulation;
    openbus::scripting::Vehicle vehicle;
    ScriptRuntime runtime(configuration, vehicle, simulation);
    auto& system = simulation.sharedVariables();
    vehicle.set("openbus_hvac_mode", 0.0F);

    system.setWeather(1, 0.5, 5.0, 6.0);
    system.updateFrame(1.0F, 0.0F, 0.0F, 0.0F);
    vehicle.updateEnvironment(system);
    runtime.update(false);
    if (vehicle.get("rain_window_front_wetness") != 0.5F ||
        vehicle.get("rain_window_norm_wetness") != 0.5F ||
        vehicle.get("rain_window_wiped_wetness") != 0.5F || vehicle.get("cabinair_temp") != 5.0F) {
        std::cerr << "scriptless vehicle did not initialize cabin temperature and window wetness\n";
        return false;
    }

    for (int i = 0; i < 4; ++i) {
        runtime.invokeKeyBinding("kw_wipermode_up", true, false);
    }
    if (vehicle.get("cockpit_wischer_drehschalter_mode") != 3.0F) {
        std::cerr << "scriptless wiper mode did not clamp at its fastest mode\n";
        return false;
    }

    system.updateFrame(1.0F, 1.0F, 0.0F, 0.0F);
    vehicle.updateEnvironment(system);
    runtime.update(false);
    const float wipedWetness = vehicle.get("rain_window_wiped_wetness");
    const float normalWetness = vehicle.get("rain_window_norm_wetness");
    const float wiperPosition = vehicle.get("rain_wiper_pos");
    if (normalWetness != 1.0F || !(wipedWetness < normalWetness) || !(wiperPosition > 0.0F)) {
        std::cerr << "scriptless wiper did not animate and clear only the wiped-window layer\n";
        return false;
    }

    system.updateFrame(0.0F, 1.0F, 0.0F, 0.0F);
    vehicle.updateEnvironment(system);
    runtime.update(false);
    const float frontWetness = vehicle.get("rain_window_front_wetness");
    if (vehicle.get("rain_window_norm_wetness") != normalWetness || frontWetness != 1.0F ||
        vehicle.get("rain_window_wiped_wetness") != wipedWetness ||
        vehicle.get("rain_wiper_pos") != wiperPosition || vehicle.get("cabinair_temp") != 5.0F) {
        std::cerr << "scriptless weather advanced with zero timegap\n";
        return false;
    }
    const float wiperPhase = vehicle.get("wiperrun");
    const float wiperRunning = vehicle.get("wiperrunning");
    const float intermittentTime = vehicle.get("wiper_intervall_time");
    for (int i = 0; i < 16; ++i) {
        system.updateFrame(0.0F, 1.0F, 0.0F, 0.0F);
        vehicle.updateEnvironment(system);
        runtime.update(false);
    }
    if (vehicle.get("rain_window_front_wetness") != frontWetness ||
        vehicle.get("rain_window_norm_wetness") != normalWetness ||
        vehicle.get("rain_window_wiped_wetness") != wipedWetness ||
        vehicle.get("wiperrun") != wiperPhase || vehicle.get("wiperrunning") != wiperRunning ||
        vehicle.get("wiper_intervall_time") != intermittentTime) {
        std::cerr << "repeated zero-timegap weather updates changed wetness or wiper state\n";
        return false;
    }

    runtime.invokeKeyBinding("cp_wischer_intervall_toggle", true, false);
    runtime.invokeKeyBinding("cp_wischer_intervall_toggle", true, false);
    if (vehicle.get("cockpit_wischer_drehschalter_mode") != 1.0F) {
        std::cerr << "scriptless intermittent wiper mode was not selectable\n";
        return false;
    }

    system.updateFrame(1.0F, 2.0F, 0.0F, 0.0F);
    vehicle.updateEnvironment(system);
    runtime.update(false);
    system.updateFrame(1.0F, 3.0F, 0.0F, 0.0F);
    vehicle.updateEnvironment(system);
    runtime.update(false);
    if (vehicle.get("wiperrunning") != 0.0F) {
        std::cerr << "scriptless wiper did not finish its active sweep after mode change\n";
        return false;
    }

    vehicle.set("rain_window_wiped_wetness", 1.0F);
    system.updateFrame(5.0F, 8.0F, 0.0F, 0.0F);
    vehicle.updateEnvironment(system);
    runtime.update(false);
    if (vehicle.get("wiperrunning") != 0.0F) {
        std::cerr << "scriptless intermittent wiper started before its interval elapsed\n";
        return false;
    }
    system.updateFrame(2.0F, 10.0F, 0.0F, 0.0F);
    vehicle.updateEnvironment(system);
    runtime.update(false);
    if (vehicle.get("wiperrunning") != 1.0F || !(vehicle.get("rain_window_wiped_wetness") < 1.0F)) {
        std::cerr << "scriptless intermittent wiper did not start and clear after its interval\n";
        return false;
    }
    system.updateFrame(1.0F, 11.0F, 0.0F, 0.0F);
    vehicle.updateEnvironment(system);
    runtime.update(false);
    if (vehicle.get("wiperrunning") != 0.0F) {
        std::cerr << "scriptless intermittent wiper did not stop after a sweep\n";
        return false;
    }

    system.setWeather(0, 0.0, 5.0, 6.0);
    vehicle.set("rain_window_front_wetness", 0.0F);
    vehicle.set("rain_window_wiped_wetness", 1.0F);
    runtime.invokeKeyBinding("cp_wischer_wascher_button", true, false);
    system.updateFrame(1.0F, 12.0F, 0.0F, 0.0F);
    vehicle.updateEnvironment(system);
    runtime.update(false);
    if (vehicle.get("rain_window_front_wetness") != 0.5F ||
        !(vehicle.get("rain_window_wiped_wetness") < 1.0F) ||
        vehicle.get("wiper_wascher_sw") != 1.0F) {
        std::cerr << "scriptless washer did not add wetness and trigger a clearing sweep\n";
        return false;
    }

    VehicleConfig thermalConfiguration;
    SimulationState thermalSimulation;
    openbus::scripting::Vehicle thermalVehicle;
    ScriptRuntime thermalRuntime(thermalConfiguration, thermalVehicle, thermalSimulation);
    auto& thermalSystem = thermalSimulation.sharedVariables();
    thermalVehicle.set("openbus_hvac_mode", 0.0F);
    thermalSystem.setWeather(0, 0.0, 5.0, 6.0);
    thermalSystem.updateFrame(1.0F, 0.0F, 0.0F, 0.0F);
    thermalVehicle.updateEnvironment(thermalSystem);
    thermalRuntime.update(false);
    thermalSystem.setWeather(0, 0.0, 25.0, 6.0);
    thermalSystem.updateFrame(900.0F, 900.0F, 0.0F, 0.0F);
    thermalVehicle.updateEnvironment(thermalSystem);
    thermalRuntime.update(false);
    const float warmedTemperature = thermalVehicle.get("cabinair_temp");
    if (!(warmedTemperature > 6.0F && warmedTemperature < 25.0F)) {
        std::cerr << "scriptless cabin did not exchange heat with ambient weather\n";
        return false;
    }

    openbus::scripting::Vehicle secondThermalVehicle;
    ScriptRuntime secondThermalRuntime(thermalConfiguration, secondThermalVehicle,
                                       thermalSimulation);
    secondThermalVehicle.set("openbus_hvac_mode", 0.0F);
    thermalSystem.setWeather(0, 0.0, 25.0, 6.0);
    thermalSystem.updateFrame(0.0F, 900.0F, 0.0F, 0.0F);
    secondThermalVehicle.updateEnvironment(thermalSystem);
    secondThermalRuntime.update(false);
    if (secondThermalVehicle.get("cabinair_temp") != 25.0F) {
        std::cerr << "second scriptless vehicle did not initialize its own cabin temperature\n";
        return false;
    }

    thermalSystem.setWeather(0, 0.0, 45.0, 6.0);
    thermalSystem.updateFrame(900.0F, 1800.0F, 0.0F, 0.0F);
    thermalVehicle.updateEnvironment(thermalSystem);
    secondThermalVehicle.updateEnvironment(thermalSystem);
    thermalRuntime.update(false);
    secondThermalRuntime.update(false);
    if (!(thermalVehicle.get("cabinair_temp") > warmedTemperature) ||
        !(secondThermalVehicle.get("cabinair_temp") > 25.0F) ||
        !(thermalVehicle.get("cabinair_temp") < secondThermalVehicle.get("cabinair_temp")) ||
        !(secondThermalVehicle.get("cabinair_temp") < 45.0F)) {
        std::cerr << "scriptless cabin thermal state was not isolated per vehicle\n";
        return false;
    }

    const float firstTemperature = thermalVehicle.get("cabinair_temp");
    const float secondTemperature = secondThermalVehicle.get("cabinair_temp");
    for (int i = 0; i < 64; ++i) {
        thermalSystem.updateFrame(0.0F, 1800.0F, 0.0F, 0.0F);
        thermalVehicle.updateEnvironment(thermalSystem);
        secondThermalVehicle.updateEnvironment(thermalSystem);
        thermalRuntime.update(false);
        secondThermalRuntime.update(false);
    }
    if (!std::isfinite(thermalVehicle.get("cabinair_temp")) ||
        !std::isfinite(secondThermalVehicle.get("cabinair_temp")) ||
        thermalVehicle.get("cabinair_temp") != firstTemperature ||
        secondThermalVehicle.get("cabinair_temp") != secondTemperature) {
        std::cerr << "repeated zero-timegap cabin updates changed or invalidated cabin state\n";
        return false;
    }

    SimulationState wetnessSimulation;
    openbus::scripting::Vehicle wetnessVehicle;
    ScriptRuntime wetnessRuntime(configuration, wetnessVehicle, wetnessSimulation);
    auto& wetnessSystem = wetnessSimulation.sharedVariables();
    wetnessSystem.setWeather(0, 0.0, 5.0, 6.0);
    wetnessSystem.updateFrame(1.0F, 0.0F, 0.0F, 0.0F);
    wetnessVehicle.updateEnvironment(wetnessSystem);
    wetnessVehicle.set("preciprate", 0.0F);
    wetnessVehicle.set("rain_window_front_wetness", std::numeric_limits<float>::quiet_NaN());
    wetnessVehicle.set("rain_window_norm_wetness", std::numeric_limits<float>::infinity());
    wetnessVehicle.set("rain_window_wiped_wetness", -std::numeric_limits<float>::infinity());
    wetnessRuntime.update(false);
    if (wetnessVehicle.get("rain_window_front_wetness") != 0.0F ||
        wetnessVehicle.get("rain_window_norm_wetness") != 0.0F ||
        wetnessVehicle.get("rain_window_wiped_wetness") != 0.0F) {
        std::cerr << "scriptless wetness did not sanitize non-finite starting values: front="
                  << wetnessVehicle.get("rain_window_front_wetness")
                  << " normal=" << wetnessVehicle.get("rain_window_norm_wetness")
                  << " wiped=" << wetnessVehicle.get("rain_window_wiped_wetness") << '\n';
        return false;
    }
    wetnessVehicle.set("preciprate", 1.0F);
    wetnessVehicle.set("rain_window_front_wetness", 1.5F);
    wetnessVehicle.set("rain_window_norm_wetness", -0.5F);
    wetnessVehicle.set("rain_window_wiped_wetness", 0.5F);
    wetnessSystem.updateFrame(2.0F, 2.0F, 0.0F, 0.0F);
    wetnessVehicle.updateEnvironment(wetnessSystem);
    wetnessVehicle.set("preciprate", 1.0F);
    wetnessRuntime.update(false);
    const auto wetnessIsBounded = [&wetnessVehicle]() {
        const std::array<float, 3> wetness = {wetnessVehicle.get("rain_window_front_wetness"),
                                              wetnessVehicle.get("rain_window_norm_wetness"),
                                              wetnessVehicle.get("rain_window_wiped_wetness")};
        return std::all_of(wetness.begin(), wetness.end(), [](float value) {
            return std::isfinite(value) && value >= 0.0F && value <= 1.0F;
        });
    };
    if (!wetnessIsBounded() || wetnessVehicle.get("rain_window_front_wetness") != 1.0F ||
        wetnessVehicle.get("rain_window_norm_wetness") != 1.0F ||
        wetnessVehicle.get("rain_window_wiped_wetness") != 1.0F) {
        std::cerr << "scriptless front, normal, or wiped wetness escaped finite [0, 1] bounds\n";
        return false;
    }
    wetnessVehicle.set("preciprate", 0.0F);
    wetnessVehicle.set("rain_window_front_wetness", -0.5F);
    wetnessVehicle.set("rain_window_norm_wetness", -0.5F);
    wetnessVehicle.set("rain_window_wiped_wetness", -0.5F);
    wetnessSystem.updateFrame(1.0F, 3.0F, 0.0F, 0.0F);
    wetnessVehicle.updateEnvironment(wetnessSystem);
    wetnessVehicle.set("preciprate", 0.0F);
    wetnessRuntime.update(false);
    if (!wetnessIsBounded() || wetnessVehicle.get("rain_window_front_wetness") != 0.0F ||
        wetnessVehicle.get("rain_window_norm_wetness") != 0.0F ||
        wetnessVehicle.get("rain_window_wiped_wetness") != 0.0F) {
        std::cerr << "scriptless front, normal, or wiped wetness did not clamp at zero\n";
        return false;
    }
    wetnessVehicle.set("cockpit_wischer_drehschalter_mode", 2.0F);
    wetnessVehicle.set("wiperrun", 0.0F);
    wetnessVehicle.set("wiperrunning", 0.0F);
    wetnessVehicle.set("rain_window_front_wetness", 0.25F);
    wetnessVehicle.set("rain_window_norm_wetness", 0.5F);
    wetnessVehicle.set("rain_window_wiped_wetness", 0.8F);
    wetnessSystem.updateFrame(1.0F, 3.0F, 0.0F, 0.0F);
    wetnessVehicle.updateEnvironment(wetnessSystem);
    wetnessVehicle.set("preciprate", 0.0F);
    wetnessRuntime.update(false);
    if (!(wetnessVehicle.get("rain_window_wiped_wetness") < 0.8F) ||
        wetnessVehicle.get("rain_window_front_wetness") != 0.25F ||
        wetnessVehicle.get("rain_window_norm_wetness") != 0.5F ||
        wetnessVehicle.get("wiperrunning") != 1.0F || !wetnessIsBounded()) {
        std::cerr << "continuous scriptless wiper did not clear only wiped wetness\n";
        return false;
    }
    return true;
}

} // namespace

int main() {
    const auto root = openbus::probe::makeProbeDirectory("openbus_script_input_probe");
    std::filesystem::create_directories(root);
    const std::string logPath = (root / "script.log").string();
#ifdef _WIN32
    if (_putenv_s("OPENBUS_LOG_FILE", logPath.c_str()) != 0) {
#else
    if (setenv("OPENBUS_LOG_FILE", logPath.c_str(), 1) != 0) {
#endif
        std::cerr << "Could not configure script probe log path\n";
        openbus::probe::removeProbeDirectory(root);
        return 1;
    }
    const auto script = root / "input.osc";
    const auto weatherScript = root / "weather_systems.osc";
    {
        std::ofstream source(weatherScript);
        source << "{init}\n(L.S.Weather_Temperature) (S.L.Cabinair_Temp)\n{end}\n"
                  "{frame}\n"
                  "(L.L.Cabinair_Temp) (L.L.heater_power) (L.S.Timegap) * + "
                  "(S.L.Cabinair_Temp)\n"
                  "(L.L.Rain_Window_Norm_Wetness) "
                  "(L.L.PrecipRate) (L.S.Timegap) * + "
                  "(L.L.wiper_power) (L.S.Timegap) * - 0 max 1 min "
                  "(S.L.Rain_Window_Norm_Wetness)\n{end}\n";
    }
    {
        std::ofstream source(script);
        source
            << "{trigger:edge}\n(L.L.edge_press) 1 + (S.L.edge_press)\n{end}\n"
               "{trigger:edge_off}\n(L.L.edge_release) 1 + (S.L.edge_release)\n{end}\n"
               "{trigger:system_environment}\n"
               "(L.S.PrecipType) (S.L.environment_preciptype)\n"
               "(L.S.PrecipRate) (S.L.environment_preciprate)\n"
               "(L.L.PrecipType) (S.L.local_preciptype)\n"
               "(L.L.PrecipRate) (S.L.local_preciprate)\n"
               "(L.L.Envir_Brightness) (S.L.local_brightness)\n"
               "(L.S.NoSound) (S.L.environment_nosound)\n"
               "(L.S.DayOfYear) (S.L.environment_dayofyear)\n"
               "(L.S.Weather_Temperature) (S.L.environment_temperature)\n"
               "(L.S.Weather_AbsHum) (S.L.environment_abshum)\n"
               "(L.S.AutoClutch) (S.L.environment_autoclutch)\n"
               "(L.S.SunAlt) (S.L.environment_sunalt)\n"
               "(L.S.Pause) (S.L.environment_pause)\n"
               "\"Stack preserved\" (S.$.string_store_first) "
               "(S.$.string_store_second)\n{end}\n"
               "{trigger:passenger_ticketing}\n"
               "0 (M.V.getticketvalue) (S.L.ticket_value_result)\n"
               "1 (M.V.getticketvalue) (S.L.nonfinite_ticket_value_result)\n"
               "0 (M.V.getticketname) (S.$.ticket_name_result)\n"
               "99 (M.V.getticketvalue) (S.L.invalid_ticket_value_result)\n"
               "-1 (M.V.getticketname) (S.$.invalid_ticket_name_result)\n"
               "2 (M.V.getticketvalue) (S.L.shared_ticket_value_result)\n"
               "2 (M.V.getticketname) (S.$.shared_ticket_name_result)\n"
               "2 (M.V.gethumancountonseat) (S.L.seat_human_count)\n"
               "7 (M.V.gethumancountonpathlink) (S.L.path_link_human_count)\n"
               "123 7.5 (M.V.gethumancountonpathlink) "
               "(S.L.invalid_path_link_human_count) + (S.L.invalid_path_link_sentinel)\n"
               "(M.V.getttlinestring) (S.$.timetable_line_result)\n"
               "1 (M.V.getttbusstopname) (S.$.timetable_destination_result)\n"
               "9 (M.V.getttbusstopname) (S.$.invalid_timetable_stop_result)\n"
               "0 (M.V.givechangecoin)\n"
               "1 (M.V.givechangecoin)\n"
               "2 (M.V.givechangecoin)\n"
               "1.5 (M.V.givechangecoin)\n"
               "-1 (M.V.givechangecoin)\n{end}\n"
               "{trigger:hof_lookups}\n"
               "999 84 (M.V.getterminusindex) (S.L.terminus_index_result) + "
               "(S.L.terminus_index_sentinel)\n"
               "999 0 (M.V.getterminuscode) (S.L.terminus_code_result) + "
               "(S.L.terminus_code_sentinel)\n"
               "0 1 (M.V.getterminusstring) (S.$.terminus_string_result)\n"
               "\" stop_b \" (M.V.getbusstopindex) (S.L.busstop_index_result)\n"
               "1 (S.L.busstop_index_sentinel)\n"
               "1 0 (M.V.getbusstopstring) (S.$.busstop_string_result)\n"
               "1000 1001 (M.V.getrouteindex) (S.L.route_index_result) + "
               "(S.L.route_index_sentinel)\n"
               "0 (M.V.getrouteterminusindex) (S.L.route_terminus_result)\n"
               "0 (M.V.getbusstopcount) (S.L.route_count_result)\n"
               "0 1 (M.V.getroutebusstopident) (S.$.route_stop_result)\n"
               "1 (M.V.getdepotstringglobal) (S.$.global_string_result)\n{end}\n"
               "{trigger:placeholder_stack}\n"
               "123 (M.V.getttterminusindex) (S.L.tt_terminus_result) + "
               "(S.L.tt_terminus_sentinel)\n"
               "123 (M.V.getttbusstopcount) (S.L.tt_count_result) + (S.L.tt_count_sentinel)\n"
               "123 (M.V.getttbusstopindex) (S.L.tt_index_result) + (S.L.tt_index_sentinel)\n"
               "123 (M.V.getttdelay) (S.L.tt_delay_result) + (S.L.tt_delay_sentinel)\n"
               "123 7 (M.V.getttbusstoparr) (S.L.tt_arrival_result) + (S.L.tt_arrival_sentinel)\n"
               "123 7 (M.V.getttbusstopdep) (S.L.tt_departure_result) + "
               "(S.L.tt_departure_sentinel)\n"
               "(L.$.lookup_ident) 123 (M.V.getbusstopindex) "
               "(S.L.busstop_result) + (S.L.busstop_sentinel) (S.$.busstop_remaining)\n"
               "123 7 (M.V.getterminusindex) (S.L.terminus_index_result) + "
               "(S.L.terminus_index_sentinel)\n"
               "123 7 (M.V.getrouteindex) (S.L.route_index_result) + (S.L.route_index_sentinel)\n"
               "123 7 (M.V.getterminuscode) (S.L.terminus_code_result) + "
               "(S.L.terminus_code_sentinel)\n"
               "123 7 (M.V.getrouteterminusindex) (S.L.route_terminus_result) + "
               "(S.L.route_terminus_sentinel)\n"
               "123 7 (M.V.getbusstopcount) (S.L.route_count_result) + (S.L.route_count_sentinel)\n"
               "123 1 2 3 (M.V.getheightabovepoint) (S.L.height_result) + (S.L.height_sentinel)\n"
               "(L.$.lookup_ident) 123 1 2 (M.V.getterminusstring) (S.L.terminus_string_sentinel) "
               "$length (S.L.terminus_string_length) $+ (S.$.terminus_string_combined)\n"
               "(L.$.lookup_ident) 123 1 2 (M.V.getbusstopstring) (S.L.busstop_string_sentinel) "
               "$length (S.L.busstop_string_length) $+ (S.$.busstop_string_combined)\n"
               "(L.$.lookup_ident) 123 1 2 (M.V.getroutebusstopident) (S.L.route_stop_sentinel) "
               "$length (S.L.route_stop_length) $+ (S.$.route_stop_combined)\n"
               "(L.$.lookup_ident) 123 1 (M.V.getdepotstringglobal) (S.L.depot_string_sentinel) "
               "$length (S.L.depot_string_length) $+ (S.$.depot_string_combined)\n{end}\n"
               "{trigger:height_provider}\n"
               "123 1 2 3 (M.V.getheightabovepoint) (S.L.height_provider_result) + "
               "(S.L.height_provider_sentinel)\n{end}\n"
               "{trigger:collision}\n"
               "(L.L.trigger_collision_count) 1 + (S.L.trigger_collision_count)\n{end}\n"
               "{trigger:int_haltewunsch}\n"
               "(L.L.trigger_int_haltewunsch_count) 1 + "
               "(S.L.trigger_int_haltewunsch_count)\n{end}\n"
               "{trigger:railbond_3}\n"
               "(L.L.trigger_railbond_count) 1 + (S.L.trigger_railbond_count)\n{end}\n"
               "{trigger:ai_scheduled_settarget}\n"
               "(L.L.trigger_ai_target_count) 1 + (S.L.trigger_ai_target_count)\n{end}\n"
               "{trigger:ai_scheduled_setbusstop}\n"
               "(L.L.trigger_ai_busstop_count) 1 + (S.L.trigger_ai_busstop_count)\n{end}\n"
               "{trigger:malfunction_gettime}\n"
               "12.5 (S.L.repair_duration)\n{end}\n"
               "{trigger:malfunction_reset}\n"
               "(L.L.trigger_malfunction_reset_count) 1 + "
               "(S.L.trigger_malfunction_reset_count)\n{end}\n"
               "{trigger:veh_tank}\n"
               "(L.L.trigger_veh_tank_count) 1 + (S.L.trigger_veh_tank_count)\n{end}\n"
               "{trigger:arrival_placeholders}\n"
               "123 7 (M.V.getarrbustimediff) (S.L.arrival_time_result) + "
               "(S.L.arrival_time_sentinel)\n"
               "(L.$.lookup_ident) 123 1 (M.V.getarrbusline) (S.L.arrival_line_sentinel) "
               "$length (S.L.arrival_line_length) $+ (S.$.arrival_line_combined)\n"
               "(L.$.lookup_ident) 123 1 (M.V.getarrbusterminus) (S.L.arrival_terminus_sentinel) "
               "$length (S.L.arrival_terminus_length) $+ (S.$.arrival_terminus_combined)\n{end}\n"
               "{trigger:arrival_provider}\n"
               "123 1 (M.V.getarrbustimediff) (S.L.arrival_provider_time_result) + "
               "(S.L.arrival_provider_time_sentinel)\n"
               "123 2 (M.V.getarrbustimediff) (S.L.arrival_provider_missing_time) + "
               "(S.L.arrival_provider_missing_time_sentinel)\n"
               "123 0 (M.V.getarrbusline) (S.L.arrival_provider_line_sentinel) "
               "(S.$.arrival_provider_line)\n"
               "123 1 (M.V.getarrbusterminus) (S.L.arrival_provider_terminus_sentinel) "
               "(S.$.arrival_provider_terminus)\n"
               "123 2 (M.V.getarrbusline) (S.$.arrival_provider_missing_line)\n{end}\n"
               "{trigger:out_of_kind_macro}\n"
               "(M.V.getttlinestring) (S.$.out_of_kind_result)\n"
               "1 (S.L.out_of_kind_followup)\n{end}\n"
               "{trigger:random_seed}\n"
               "123 (L.L.random_seed) (M.V.nrspecrandom) "
               "(S.L.random_result) + (S.L.random_sentinel)\n{end}\n"
               "{trigger:held}\n(L.L.held_press) 1 + (S.L.held_press)\n"
               "(L.S.Timegap) (S.L.key_time)\n(L.S.mouse_x) (S.L.key_mouse)\n{end}\n"
               "{trigger:held_off}\n(L.L.held_release) 1 + (S.L.held_release)\n{end}\n"
               "{trigger:bus_20h-switch}\n"
               "(L.L.door_20h_sw) ! (S.L.door_20h_sw)\n"
               "(L.L.brake_press_count) 1 + (S.L.brake_press_count)\n{end}\n"
               "{trigger:bus_doorfront0}\n"
               "(L.L.door_20h_sw)\n{if}\n(M.L.request_front)\n{endif}\n{end}\n"
               "{macro:request_front}\n1 &&\n{if}\n"
               "1 (S.L.front_door_request)\n{endif}\n{end}\n"
               "{trigger:bus_doorfront0_off}\n0 (S.L.front_door_request)\n{end}\n"
               "{trigger:conditional}\n"
               "5 {if} (S.L.condition_true) {endif}\n"
               "0 {if} 99 {else} (S.L.condition_false) {endif}\n"
               "1 2 + {if} (S.L.condition_folded) {endif}\n"
               "1 ! {if} 99 {else} (S.L.condition_negated) {endif}\n"
               "1 {if} (M.L.conditional_gate) {endif}\n{end}\n"
               "{macro:conditional_gate}\n"
               "1 && {if} 7 (S.L.condition_macro) {endif}\n{end}\n"
               "{trigger:control}\n(L.L.press_count) 1 + (S.L.press_count)\n{end}\n"
               "{trigger:control_drag}\n(L.L.drag_count) 1 + (S.L.drag_count)\n"
               "(L.S.mouse_x) (S.L.drag_dx)\n(L.S.mouse_y) (S.L.drag_dy)\n"
               "(L.S.Timegap) (S.L.drag_time)\n{end}\n"
               "{trigger:dragonly_drag}\n(L.L.dragonly_count) 1 + (S.L.dragonly_count)\n"
               "(L.S.mouse_y) (S.L.dragonly_y)\n{end}\n"
               "{trigger:control_off}\n(L.L.release_count) 1 + (S.L.release_count)\n"
               "(L.S.mouse_y) (S.L.release_mouse)\n{end}\n"
               "{trigger:precedence}\n1 (S.L.precedence_value)\n{end}\n";
    }
    {
        std::ofstream hof(root / "fixture.hof");
        hof << "stringcount_terminus\n2\n"
               "stringcount_busstop\n2\n"
               "[addterminus]\n42\nTERM42\nCity Center\nHauptbahnhof\n"
               "[addterminus]\n84\nTERM84\nAirport\nFlughafen\n"
               "[addbusstop]\nSTOP_A\nCentral Station\nHbf\n"
               "[addbusstop]\nSTOP_B\nAirport\nAirport stop\n"
               "[infosystem_trip]\n1001\nRoute A\n7\n100\n"
               "[infosystem_busstop_list]\n2\nSTOP_A\nSTOP_B\n"
               "[global_strings]\n2\nTransit Company\nCity Transport\n";
    }
    std::string error;
    if (!convertOscToLua(script, generatedLuaPath(script), error)) {
        std::cerr << error << '\n';
        return 1;
    }
    const auto overrideScript = root / "override.osc";
    {
        std::ofstream source(overrideScript);
        source << "{trigger:precedence}\n2 (S.L.precedence_value)\n{end}\n";
    }
    if (!convertOscToLua(overrideScript, generatedLuaPath(overrideScript), error)) {
        std::cerr << error << '\n';
        return 1;
    }
    if (!convertOscToLua(weatherScript, generatedLuaPath(weatherScript), error)) {
        std::cerr << error << '\n';
        return 1;
    }
    {
        std::ofstream lua(generatedLuaPath(script), std::ios::app);
        lua << "\nfunction trigger_failed_drag() error('expected probe failure') end\n";
    }
    VehicleConfig configuration;
    configuration.sourcePath = root / "input.bus";
    configuration.scripts = {script.filename().string(), overrideScript.filename().string()};
    const bool nativePassed = check(configuration, "native");
    const bool luaPassed = check(configuration, "lua");
    const bool nativeHofPassed = checkHofMacros(configuration, "native");
    const bool luaHofPassed = checkHofMacros(configuration, "lua");
    const bool nativeSceneryPassed = checkSceneryPlaceholders(configuration, "native");
    const bool luaSceneryPassed = checkSceneryPlaceholders(configuration, "lua");
    const bool nativeHeightPassed = checkHeightProvider(configuration, "native");
    const bool luaHeightPassed = checkHeightProvider(configuration, "lua");
    const bool nativeTriggersPassed = checkSystemTriggers(configuration, "native");
    const bool luaTriggersPassed = checkSystemTriggers(configuration, "lua");
    const bool nativePrecedencePassed = checkScriptPrecedence(configuration, "native");
    const bool luaPrecedencePassed = checkScriptPrecedence(configuration, "lua");
    VehicleConfig weatherConfiguration;
    weatherConfiguration.sourcePath = root / "weather.bus";
    weatherConfiguration.scripts = {weatherScript.filename().string()};
    const bool nativeWeatherPassed = checkAuthoredWeatherSystems(weatherConfiguration, "native");
    const bool luaWeatherPassed = checkAuthoredWeatherSystems(weatherConfiguration, "lua");
    const bool scriptlessWeatherPassed = checkScriptlessWeatherFallback();
    Logger::Flush();
    std::ifstream logInput(logPath);
    const bool logOpened = logInput.is_open();
    const std::string log((std::istreambuf_iterator<char>(logInput)),
                          std::istreambuf_iterator<char>());
    bool warningCountsValid = logOpened;
    for (const std::string& message : {
             std::string("system macro getbusstopindex has no provider data available"),
             std::string("system macro getterminusindex has no provider data available"),
             std::string("system macro getterminuscode has no provider data available"),
             std::string("system macro getterminusstring has no provider data available"),
             std::string("system macro getbusstopstring has no provider data available"),
             std::string("system macro getrouteindex has no provider data available"),
             std::string("system macro getrouteterminusindex has no provider data available"),
             std::string("system macro getbusstopcount has no provider data available"),
             std::string("system macro getroutebusstopident has no provider data available"),
             std::string("system macro getdepotstringglobal has no provider data available"),
             std::string("system macro getarrbusline has no provider data available"),
             std::string("system macro getarrbusterminus has no provider data available"),
             std::string("system macro getarrbustimediff has no provider data available"),
             std::string("system macro getheightabovepoint has no provider data available"),
             std::string("NrSpecRandom seed is outside the supported range"),
         }) {
        std::size_t count = 0;
        std::size_t offset = 0;
        while ((offset = log.find(message, offset)) != std::string::npos) {
            ++count;
            offset += message.size();
        }
        if (count != 2) {
            std::cerr << "Expected one warning per backend for " << message << ", got " << count
                      << '\n';
            warningCountsValid = false;
        }
    }
    logInput.close();
    openbus::probe::removeProbeDirectory(root);
    return nativePassed && luaPassed && nativeHofPassed && luaHofPassed && nativeSceneryPassed &&
                   luaSceneryPassed && nativeHeightPassed && luaHeightPassed &&
                   nativeTriggersPassed && luaTriggersPassed && nativePrecedencePassed &&
                   luaPrecedencePassed && nativeWeatherPassed && luaWeatherPassed &&
                   scriptlessWeatherPassed && warningCountsValid
               ? 0
               : 1;
}