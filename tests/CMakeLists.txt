# Probe executables. Each probe links the module library it exercises instead
# of recompiling individual sources, so probes always test the same objects the
# game links.

set(OPENBUS_FIXTURES "${CMAKE_CURRENT_SOURCE_DIR}/fixtures")

# openbus_add_probe(<name> <source> LIBS <libs...> [ARGS <args...>] [NO_TEST])
function(openbus_add_probe name source)
    cmake_parse_arguments(ARG "NO_TEST" "" "LIBS;ARGS" ${ARGN})
    add_executable(${name} ${source})
    target_link_libraries(${name} PRIVATE ${ARG_LIBS})
    if(NOT ARG_NO_TEST)
        add_test(NAME ${name} COMMAND ${name} ${ARG_ARGS})
    endif()
endfunction()

if(OPENBUS_BUILD_VULKAN_PROBE)
    openbus_add_probe(OpenBusVulkanBackendProbe VulkanBackendProbe.cpp
        LIBS openbus_vulkan_backend)
endif()

# PerfTrace is compiled directly so both instrumentation modes can be tested
# regardless of the OPENBUS_ENABLE_PERF_TRACE setting used for the modules.
foreach(variant IN ITEMS Enabled Disabled)
    if(variant STREQUAL "Enabled")
        set(probe OpenBusPerfTraceProbe)
        set(enabled 1)
    else()
        set(probe OpenBusPerfTraceDisabledProbe)
        set(enabled 0)
    endif()
    add_executable(${probe} PerfTraceProbe.cpp "${OPENBUS_SOURCE_ROOT}/core/PerfTrace.cpp")
    target_include_directories(${probe} PRIVATE "${OPENBUS_SOURCE_ROOT}")
    target_compile_definitions(${probe} PRIVATE OPENBUS_ENABLE_PERF_TRACE=${enabled})
    target_link_libraries(${probe} PRIVATE Threads::Threads)
endforeach()
foreach(mode IN ITEMS toggle autostart cap failure sampling escaping)
    add_test(NAME OpenBusPerfTraceProbe.${mode} COMMAND OpenBusPerfTraceProbe ${mode})
endforeach()
add_test(NAME OpenBusPerfTraceDisabledProbe COMMAND OpenBusPerfTraceDisabledProbe)

# Core / configuration
add_executable(OpenBusThreadAffinityProbe ThreadAffinityProbe.cpp)
target_include_directories(OpenBusThreadAffinityProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
add_test(NAME OpenBusThreadAffinityProbe COMMAND OpenBusThreadAffinityProbe)
add_executable(OpenBusRenderBenchmarkStatsProbe RenderBenchmarkStatsProbe.cpp)
target_include_directories(OpenBusRenderBenchmarkStatsProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
add_test(NAME OpenBusRenderBenchmarkStatsProbe COMMAND OpenBusRenderBenchmarkStatsProbe)
openbus_add_probe(OpenBusFrameTimingProbe FrameTimingProbe.cpp LIBS openbus_core)
target_sources(OpenBusFrameTimingProbe PRIVATE "${OPENBUS_SOURCE_ROOT}/app/runtime/FrameTiming.cpp")
openbus_add_probe(OpenBusAtomicFileProbe AtomicFileProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusVehicleGeometryCacheProbe VehicleGeometryCacheProbe.cpp
    LIBS openbus_assets openbus_core)
# The loader is compiled separately so lookup hooks never enter openbus_config.
# This lookup witness is not connected to production vehicle loading.
openbus_add_probe(OpenBusVehicleFileDependenciesProbe VehicleFileDependenciesProbe.cpp
    LIBS openbus_config openbus_assets openbus_osc openbus_core)
target_sources(OpenBusVehicleFileDependenciesProbe PRIVATE
    "${OPENBUS_SOURCE_ROOT}/app/vehicle/VehicleFileDependencies.cpp"
    "${OPENBUS_SOURCE_ROOT}/config/ModelConfigLoader.cpp"
    "${OPENBUS_SOURCE_ROOT}/assets/VehicleO3DSourceCache.cpp")
target_compile_definitions(OpenBusVehicleFileDependenciesProbe PRIVATE
    OPENBUS_VEHICLE_DEPENDENCIES_PROBE_HOOKS OPENBUS_VEHICLE_MESH_LOOKUP_PROBE
    "OPENBUS_VEHICLE_O3D_BUILD_ID=\"probe-only-not-production\"")
set_tests_properties(OpenBusVehicleFileDependenciesProbe PROPERTIES TIMEOUT 60)
# Compile this unintegrated groundwork only into probes. The enabled variant's
# synthetic identity is for testing and must never be used by production.
foreach(variant IN ITEMS Enabled NoIdentity)
    set(probe OpenBusVehicleO3DSourceCache${variant}Probe)
    openbus_add_probe(${probe} VehicleO3DSourceCacheProbe.cpp LIBS openbus_assets openbus_core)
    target_sources(${probe} PRIVATE "${OPENBUS_SOURCE_ROOT}/assets/VehicleO3DSourceCache.cpp")
    if(variant STREQUAL "Enabled")
        target_compile_definitions(${probe} PRIVATE
            OPENBUS_VEHICLE_O3D_TEST_IDENTITY
            OPENBUS_VEHICLE_O3D_PROBE_HOOKS
            "OPENBUS_VEHICLE_O3D_BUILD_ID=\"probe-only-not-production\"")
    endif()
endforeach()
openbus_add_probe(OpenBusLoggerProbe LoggerProbe.cpp LIBS openbus_core)
if(WIN32 OR CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_library(OpenBusSteamApiFixture SHARED SteamApiFixture.cpp)
    add_library(OpenBusSteamApiIncompleteFixture SHARED SteamApiFixture.cpp)
    set_target_properties(OpenBusSteamApiFixture OpenBusSteamApiIncompleteFixture PROPERTIES
        WINDOWS_EXPORT_ALL_SYMBOLS ON)
    target_compile_definitions(OpenBusSteamApiIncompleteFixture PRIVATE OPENBUS_FIXTURE_INCOMPLETE)
    add_executable(OpenBusSteamPresenceProbe SteamPresenceProbe.cpp
        "${OPENBUS_SOURCE_ROOT}/app/SteamPresence.cpp")
    target_link_libraries(OpenBusSteamPresenceProbe PRIVATE openbus_core ${CMAKE_DL_LIBS})
    add_dependencies(OpenBusSteamPresenceProbe OpenBusSteamApiFixture
        OpenBusSteamApiIncompleteFixture)
    add_test(NAME OpenBusSteamPresenceProbe COMMAND OpenBusSteamPresenceProbe
        "$<TARGET_FILE:OpenBusSteamApiFixture>" "$<TARGET_FILE:OpenBusSteamApiIncompleteFixture>")
endif()
add_test(NAME OpenBusLoggerProbe.invalid-path COMMAND OpenBusLoggerProbe invalid-path)
add_test(NAME OpenBusLoggerProbe.write-failure COMMAND OpenBusLoggerProbe write-failure)
add_test(NAME OpenBusLoggerProbe.trace COMMAND OpenBusLoggerProbe trace)
add_test(NAME OpenBusLoggerProbe.markers COMMAND OpenBusLoggerProbe markers)
set_tests_properties(OpenBusLoggerProbe.write-failure PROPERTIES SKIP_RETURN_CODE 77)
openbus_add_probe(OpenBusVariablesProbe VariablesProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusGameControlApiProbe GameControlApiProbe.cpp
    LIBS openbus_control openbus_http_headers openbus_json_headers Threads::Threads)
openbus_add_probe(OpenBusSolarLightingProbe SolarLightingProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusWeatherEnvironmentProbe WeatherEnvironmentProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusWeatherTransitionProbe WeatherTransitionProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusCabinClimateProbe CabinClimateProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusWindshieldWaterProbe WindshieldWaterProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusWeatherOpticsProbe WeatherOpticsProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusWeatherSelectionProbe WeatherSelectionProbe.cpp LIBS openbus_core
    ARGS "${OPENBUS_SOURCE_ROOT}/metar/metar_station_details.csv")
openbus_add_probe(OpenBusActiveMetarStationsProbe ActiveMetarStationsProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusWeatherPresetProbe WeatherPresetProbe.cpp LIBS openbus_config
    ARGS "${OPENBUS_FIXTURES}/weather")
openbus_add_probe(OpenBusMetarProbe MetarProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusMetarNoaaProbe MetarNoaaProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusMetarNoaaCacheProbe MetarNoaaCacheProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusConfigurationParserProbe ConfigurationParserProbe.cpp
    LIBS openbus_config)
openbus_add_probe(OpenBusSceneryObjectConfigProbe SceneryObjectConfigProbe.cpp
    LIBS openbus_config openbus_map)
openbus_add_probe(OpenBusModelConfigProbe ModelConfigProbe.cpp LIBS openbus_config openbus_osc)
add_test(NAME OpenBusModelLogRegressionProbe COMMAND OpenBusModelConfigProbe --log-regression)
openbus_add_probe(OpenBusWavPcmProbe WavPcmProbe.cpp LIBS openbus_audio)
openbus_add_probe(OpenBusVehicleConfigProbe VehicleConfigProbe.cpp
    LIBS openbus_config openbus_osc openbus_physics)
if(OPENBUS_TEST_OMSI_ROOT)
    foreach(cabin IN ITEMS
        "MAN_SD200/Model/passengercabin.cfg"
        "MAN_SD202/Model/passengercabin_D92.cfg"
        "Dennis_Enviro400/model/passengercabin.cfg"
        "HH109_Stadtbus_VHHPVG_AI/Model/passengercabin_solo_atron.cfg"
        "London Citybus 400/model/passengercabin_Dual-Door.cfg")
        if(EXISTS "${OPENBUS_TEST_OMSI_ROOT}/Vehicles/${cabin}")
            get_filename_component(vehicle "${cabin}" DIRECTORY)
            get_filename_component(vehicle "${vehicle}" DIRECTORY)
            add_test(NAME "OpenBusInstalledCabin.${vehicle}.ticket-points"
                COMMAND OpenBusVehicleConfigProbe --inspect-ticket-points
                    "${OPENBUS_TEST_OMSI_ROOT}/Vehicles/${cabin}")
            set_tests_properties("OpenBusInstalledCabin.${vehicle}.ticket-points"
                PROPERTIES LABELS "installed-vehicles")
        endif()
    endforeach()
endif()
openbus_add_probe(OpenBusBusOverridesProbe BusOverridesProbe.cpp
    LIBS openbus_bus_overrides)
openbus_add_probe(OpenBusVehicleControlCableProbe VehicleControlCableProbe.cpp
    LIBS openbus_core)
openbus_add_probe(OpenBusVehicleCatalogProbe VehicleCatalogProbe.cpp LIBS openbus_config)
openbus_add_probe(OpenBusAiSpotlightSchedulerProbe AiSpotlightSchedulerProbe.cpp)
target_include_directories(OpenBusAiSpotlightSchedulerProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
openbus_add_probe(OpenBusSpotlightShadowSchedulingProbe SpotlightShadowSchedulingProbe.cpp)
target_include_directories(OpenBusSpotlightShadowSchedulingProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
openbus_add_probe(OpenBusSpotlightShadowCameraProbe SpotlightShadowCameraProbe.cpp
    LIBS openbus_render)
openbus_add_probe(OpenBusDirectionalShadowCameraProbe DirectionalShadowCameraProbe.cpp
    LIBS openbus_render)
add_executable(OpenBusVehiclePreferencesProbe VehiclePreferencesProbe.cpp
    "${OPENBUS_SOURCE_ROOT}/app/vehicle/VehiclePreferences.cpp")
target_include_directories(OpenBusVehiclePreferencesProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
target_link_libraries(OpenBusVehiclePreferencesProbe PRIVATE openbus_core)
add_test(NAME OpenBusVehiclePreferencesProbe COMMAND OpenBusVehiclePreferencesProbe)
add_executable(OpenBusVehicleDefinitionProbe VehicleDefinitionProbe.cpp
    "${OPENBUS_SOURCE_ROOT}/app/vehicle/VehicleDefinition.cpp")
target_include_directories(OpenBusVehicleDefinitionProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
target_link_libraries(OpenBusVehicleDefinitionProbe PRIVATE openbus_config openbus_core
    openbus_render)
add_test(NAME OpenBusVehicleDefinitionProbe COMMAND OpenBusVehicleDefinitionProbe)
openbus_add_probe(OpenBusHumanConfigProbe HumanConfigLoaderProbe.cpp
    LIBS openbus_config
    ARGS "${OPENBUS_FIXTURES}/human_driver.hum")
openbus_add_probe(OpenBusHumanSkinningProbe HumanSkinningProbe.cpp LIBS openbus_human_geometry)
openbus_add_probe(OpenBusAiDriverPlacementProbe AiDriverPlacementProbe.cpp
    LIBS openbus_config openbus_map openbus_motion_data)
target_include_directories(OpenBusAiDriverPlacementProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")

# Input
openbus_add_probe(OpenBusScopedSwapIntervalProbe ScopedSwapIntervalProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusMousePickGeometryProbe MousePickGeometryProbe.cpp LIBS openbus_input)
openbus_add_probe(OpenBusMouseControlMappingProbe MouseControlMappingProbe.cpp LIBS openbus_input)
openbus_add_probe(OpenBusVehicleInputBindingsProbe VehicleInputBindingsProbe.cpp
    LIBS openbus_input)
openbus_add_probe(OpenBusRenderLoopInputPolicyProbe RenderLoopInputPolicyProbe.cpp
    LIBS openbus_core)
target_include_directories(OpenBusRenderLoopInputPolicyProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")

# Assets
openbus_add_probe(OpenBusObjLoaderProbe ObjLoaderProbe.cpp LIBS openbus_assets)
openbus_add_probe(OpenBusScreenshotWriterProbe ScreenshotWriterProbe.cpp
    LIBS openbus_assets)
openbus_add_probe(OpenBusTextureLoaderProbe TextureLoaderProbe.cpp LIBS openbus_assets)
# Compile the scaler separately so cancellation can be requested inside its active loop.
openbus_add_probe(OpenBusTextureScalingCancellationProbe TextureScalingCancellationProbe.cpp
    LIBS openbus_assets TIFF::TIFF)
target_sources(OpenBusTextureScalingCancellationProbe PRIVATE
    "${OPENBUS_SOURCE_ROOT}/assets/TextureLoader.cpp")
target_compile_definitions(OpenBusTextureScalingCancellationProbe PRIVATE
    OPENBUS_TEXTURE_SCALING_PROBE_HOOKS)
if(WIN32)
    target_compile_definitions(OpenBusTextureScalingCancellationProbe PRIVATE _CRT_SECURE_NO_WARNINGS)
endif()
openbus_add_probe(OpenBusVehicleTextureResolverProbe VehicleTextureResolverProbe.cpp
    LIBS openbus_assets Threads::Threads)
openbus_add_probe(OpenBusPreparedMapTexturesProbe PreparedMapTexturesProbe.cpp LIBS openbus_assets)
openbus_add_probe(OpenBusPreparedTerrainTexturePathsProbe PreparedTerrainTexturePathsProbe.cpp
    LIBS openbus_assets)
openbus_add_probe(OpenBusPreparedSceneryDecodeProbe PreparedSceneryDecodeProbe.cpp
    LIBS openbus_scenery_preparation)
openbus_add_probe(OpenBusSharedMapTextureImagesProbe SharedMapTextureImagesProbe.cpp
    LIBS openbus_assets Threads::Threads)
openbus_add_probe(OpenBusO3DLoaderProbe O3DLoaderProbe.cpp LIBS openbus_assets
    ARGS "${PROJECT_SOURCE_DIR}/uno3d/SitzeU.o3d")
openbus_add_probe(OpenBusO3DBonesProbe O3DBonesProbe.cpp LIBS openbus_assets)
openbus_add_probe(OpenBusO3DAllocationProbe O3DAllocationProbe.cpp LIBS openbus_assets)
# Exercise text-X geometry parsing without requiring a graphics context.
openbus_add_probe(OpenBusXLoaderProbe XLoaderProbe.cpp LIBS openbus_assets ZLIB::ZLIB
    ARGS "${OPENBUS_FIXTURES}/scenery_text_mesh.x")

# Physics
openbus_add_probe(OpenBusOnFootMovementProbe OnFootMovementProbe.cpp LIBS openbus_physics)
openbus_add_probe(OpenBusPhysicsProbe BusSimulationSteeringProbe.cpp LIBS openbus_physics)
openbus_add_probe(OpenBusStabilityProbe BusSimulationStabilityProbe.cpp LIBS openbus_physics)
openbus_add_probe(OpenBusPhysicsStressProbe BusSimulationStressProbe.cpp
    LIBS openbus_physics openbus_render)
openbus_add_probe(OpenBusMapPhysicsProbe BusMapPhysicsProbe.cpp
    LIBS openbus_map NO_TEST)
openbus_add_probe(OpenBusPhysicsContactProbe BusSimulationContactProbe.cpp LIBS openbus_physics)
openbus_add_probe(OpenBusWorldCollisionThreadProbe WorldCollisionThreadProbe.cpp
    LIBS openbus_physics Threads::Threads)
openbus_add_probe(OpenBusRoadFeaturesProbe RoadFeaturesProbe.cpp LIBS openbus_physics)
openbus_add_probe(OpenBusBusConfigurationCollisionProbe BusConfigurationCollisionProbe.cpp
    LIBS openbus_physics)
openbus_add_probe(OpenBusArticulatedConfigurationProbe ArticulatedConfigurationProbe.cpp
    LIBS openbus_physics)
openbus_add_probe(OpenBusArticulatedStepProbe BusSimulationArticulatedStepProbe.cpp
    LIBS openbus_physics)

# Map
openbus_add_probe(OpenBusMapConfigProbe MapConfigLoaderProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusMapAiSettingsProbe MapAiSettingsProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusMapUnscheduledTrafficDensityProbe MapUnscheduledTrafficDensityProbe.cpp
    LIBS openbus_map)
openbus_add_probe(OpenBusMapSkyTexturePathProbe MapSkyTexturePathProbe.cpp LIBS openbus_core
    ARGS "${OPENBUS_FIXTURES}/map_sky_texture")
openbus_add_probe(OpenBusOmsiSkyConfigurationProbe OmsiSkyConfigurationProbe.cpp
    LIBS openbus_assets openbus_config openbus_core openbus_render
    ARGS "${OPENBUS_FIXTURES}/omsi_sky_configuration")
openbus_add_probe(OpenBusMapAssetValidationProbe MapAssetValidationProbe.cpp LIBS openbus_map)
target_sources(OpenBusMapAssetValidationProbe PRIVATE
    MapAssetValidationBaseProbe.cpp
    MapAssetValidationScenariosProbe.cpp)
openbus_add_probe(OpenBusMapBakeArchiveProbe MapBakeArchiveProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusMapBakeMapIndexProbe MapBakeMapIndexProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusMapBakeManifestProbe MapBakeManifestProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusMapHofCompatibilityProbe MapHofCompatibilityProbe.cpp
    LIBS openbus_map openbus_scripting NO_TEST)
target_sources(OpenBusMapHofCompatibilityProbe PRIVATE
    "${OPENBUS_SOURCE_ROOT}/app/traffic/PassengerNetwork.cpp"
    "${OPENBUS_SOURCE_ROOT}/app/traffic/PlayerTimetableController.cpp")
openbus_copy_lua_runtime(OpenBusMapHofCompatibilityProbe)
openbus_add_probe(OpenBusMapChronoTileProbe MapChronoTileProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusMapChronoTimetableProbe MapChronoTimetableProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusMapSplineGeometryProbe MapSplineGeometryProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusMapRoadGeometryProbe MapRoadGeometryProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusMapCoordinatesProbe MapCoordinatesProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusMapWaterGeometryProbe MapWaterGeometryProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusMapSurfaceGeometryProbe MapSurfaceGeometryProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusMapSceneryPlacementProbe MapSceneryPlacementProbe.cpp
    LIBS openbus_map)
add_executable(OpenBusMapModelPositioningValidationProbe
    MapModelPositioningValidationProbe.cpp
    "${PROJECT_SOURCE_DIR}/tools/MapModelPositioningValidation.cpp"
)
target_include_directories(OpenBusMapModelPositioningValidationProbe PRIVATE
    "${PROJECT_SOURCE_DIR}/tools")
target_link_libraries(OpenBusMapModelPositioningValidationProbe PRIVATE openbus_map)
add_test(NAME OpenBusMapModelPositioningValidationProbe
    COMMAND OpenBusMapModelPositioningValidationProbe)
openbus_add_probe(OpenBusSceneryMaterialRuntimeProbe SceneryMaterialRuntimeProbe.cpp
    LIBS openbus_map)
openbus_add_probe(OpenBusMapCollisionBuilderProbe MapCollisionBuilderProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusMapRoadCollisionSourceIndexProbe MapRoadCollisionSourceIndexProbe.cpp
    LIBS openbus_map)
target_sources(OpenBusMapRoadCollisionSourceIndexProbe PRIVATE
    "${OPENBUS_SOURCE_ROOT}/map/collision/MapRoadCollisionSourceIndex.cpp")
openbus_add_probe(OpenBusMapCollisionStreamerProbe MapCollisionStreamerProbe.cpp
    LIBS openbus_map)
target_sources(OpenBusMapCollisionStreamerProbe PRIVATE
    "${OPENBUS_SOURCE_ROOT}/map/collision/MapCollisionStreamer.cpp")
target_compile_definitions(OpenBusMapCollisionStreamerProbe PRIVATE
    OPENBUS_COLLISION_STREAMER_PROBE_HOOKS)
set_tests_properties(OpenBusMapCollisionStreamerProbe PROPERTIES TIMEOUT 30)
openbus_add_probe(OpenBusMapCollisionSeamProbe MapCollisionSeamProbe.cpp
    LIBS openbus_map)
openbus_add_probe(OpenBusMapSplineProfileProbe MapSplineProfileProbe.cpp LIBS openbus_map
    ARGS
        "${OPENBUS_FIXTURES}/map_spline_profile.sli"
        "${OPENBUS_FIXTURES}/map_spline_profile_explicit_cant_width.sli"
        "${OPENBUS_FIXTURES}/map_spline_profile_no_collision.sli")
add_test(NAME OpenBusMapSplineMalformedPointProbe COMMAND OpenBusMapSplineProfileProbe
    --malformed "${OPENBUS_FIXTURES}/map_spline_profile_malformed.sli")
set_tests_properties(OpenBusMapSplineMalformedPointProbe PROPERTIES
    PASS_REGULAR_EXPRESSION "expected four finite numeric fields.*map_spline_profile_malformed.sli line=10")
add_test(NAME OpenBusMapSplineTruncatedPointProbe COMMAND OpenBusMapSplineProfileProbe
    --malformed "${OPENBUS_FIXTURES}/map_spline_profile_malformed.sli")
set_tests_properties(OpenBusMapSplineTruncatedPointProbe PROPERTIES
    PASS_REGULAR_EXPRESSION "expected four finite numeric fields.*map_spline_profile_malformed.sli line=15")
add_test(NAME OpenBusMapSplineMalformedStripProbe COMMAND OpenBusMapSplineProfileProbe
    --malformed "${OPENBUS_FIXTURES}/map_spline_profile_malformed.sli")
set_tests_properties(OpenBusMapSplineMalformedStripProbe PROPERTIES
    PASS_REGULAR_EXPRESSION "invalid texture index.*map_spline_profile_malformed.sli line=24")
add_test(NAME OpenBusMapSplineMissingStripIndexProbe COMMAND OpenBusMapSplineProfileProbe
    --malformed "${OPENBUS_FIXTURES}/map_spline_profile_malformed.sli")
set_tests_properties(OpenBusMapSplineMissingStripIndexProbe PROPERTIES
    PASS_REGULAR_EXPRESSION "missing texture index.*map_spline_profile_malformed.sli line=23")
add_test(NAME OpenBusMapSplineInspectionProbe COMMAND OpenBusMapSplineProfileProbe
    --inspect "${OPENBUS_FIXTURES}/map_spline_profile_mixed_case.sli")
set_tests_properties(OpenBusMapSplineInspectionProbe PROPERTIES
    PASS_REGULAR_EXPRESSION "profile strips: 1, renderable: 1, fewer than two points: 0, invalid texture index: 0")
openbus_add_probe(OpenBusMapTrafficRuntimeProbe MapTrafficRuntimeProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusPlayerSignalApproachProbe PlayerSignalApproachProbe.cpp
    LIBS openbus_render openbus_config openbus_map
    ARGS "${OPENBUS_FIXTURES}/traffic_signal_approachdist.sco"
         "${OPENBUS_FIXTURES}/traffic_signal_approachdist_default.sco")
openbus_add_probe(OpenBusRailVehicleRuntimeProbe MapRailVehicleRuntimeProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusRailConsistIntegrationProbe RailConsistIntegrationProbe.cpp
    LIBS openbus_config openbus_map)
target_sources(OpenBusMapTrafficRuntimeProbe PRIVATE
    MapTrafficBenchmarkProbe.cpp
    MapTrafficDrivingProbe.cpp
    MapTrafficDrivingScenariosProbe.cpp
    MapTrafficPassengerProbe.cpp
    MapTrafficPassengerServiceProbe.cpp
    MapTrafficRouteRulesProbe.cpp
    "${OPENBUS_SOURCE_ROOT}/app/traffic/PassengerNetwork.cpp"
    "${OPENBUS_SOURCE_ROOT}/app/traffic/PlayerTripPolicy.cpp"
    "${OPENBUS_SOURCE_ROOT}/app/traffic/PlayerTimetableController.cpp"
    "${OPENBUS_SOURCE_ROOT}/app/traffic/ScheduledBusTiming.cpp")
openbus_add_probe(OpenBusTrafficDebugDirectionProbe TrafficDebugDirectionProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusTrafficPresentationProbe TrafficPresentationProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusArticulatedTrafficPlacementProbe ArticulatedTrafficPlacementProbe.cpp
    LIBS openbus_map)
openbus_add_probe(OpenBusArticulatedTrafficFootprintProbe ArticulatedTrafficFootprintProbe.cpp
    LIBS openbus_map)
add_executable(OpenBusMapTrafficWorkerProbe MapTrafficWorkerProbe.cpp
    "${OPENBUS_SOURCE_ROOT}/app/traffic/MapTrafficWorker.cpp")
target_include_directories(OpenBusMapTrafficWorkerProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
target_link_libraries(OpenBusMapTrafficWorkerProbe PRIVATE openbus_map)
add_test(NAME OpenBusMapTrafficWorkerProbe COMMAND OpenBusMapTrafficWorkerProbe)
add_executable(OpenBusMapTrafficWorkerReplayProbe MapTrafficWorkerReplayProbe.cpp
    "${OPENBUS_SOURCE_ROOT}/app/traffic/MapTrafficWorker.cpp")
target_include_directories(OpenBusMapTrafficWorkerReplayProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
target_link_libraries(OpenBusMapTrafficWorkerReplayProbe PRIVATE openbus_map)
add_test(NAME OpenBusMapTrafficWorkerReplayProbe COMMAND OpenBusMapTrafficWorkerReplayProbe)
set_tests_properties(OpenBusMapTrafficWorkerReplayProbe PROPERTIES TIMEOUT 10)
add_executable(OpenBusMapTrafficWorkerLifecycleProbe MapTrafficWorkerLifecycleProbe.cpp
    "${OPENBUS_SOURCE_ROOT}/app/traffic/MapTrafficWorker.cpp")
target_include_directories(OpenBusMapTrafficWorkerLifecycleProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
target_link_libraries(OpenBusMapTrafficWorkerLifecycleProbe PRIVATE openbus_map)
add_test(NAME OpenBusMapTrafficWorkerLifecycleProbe
    COMMAND OpenBusMapTrafficWorkerLifecycleProbe)
set_tests_properties(OpenBusMapTrafficWorkerLifecycleProbe PROPERTIES TIMEOUT 10)
add_test(NAME OpenBusMapTrafficIncrementalLaneNetworkProbe
    COMMAND OpenBusMapTrafficRuntimeProbe --incremental-lane-network)
add_test(NAME OpenBusMapTrafficTJunctionProbe
    COMMAND OpenBusMapTrafficRuntimeProbe --t-junction)
add_test(NAME OpenBusMapTrafficJunctionSubstepProbe
    COMMAND OpenBusMapTrafficRuntimeProbe --junction-substep-equivalence)
add_test(NAME OpenBusMapTrafficRightOfWayProbe
    COMMAND OpenBusMapTrafficRuntimeProbe --default-right-of-way)
add_test(NAME OpenBusMapTrafficPriorityOrderProbe
    COMMAND OpenBusMapTrafficRuntimeProbe --authored-priority-order)
add_test(NAME OpenBusMapTrafficDenseQueueProbe
    COMMAND OpenBusMapTrafficRuntimeProbe --dense-queue)
add_test(NAME OpenBusMapTrafficMixedQueueProbe
    COMMAND OpenBusMapTrafficRuntimeProbe --mixed-queue)
add_test(NAME OpenBusMapTrafficOppositeLaneProbe
    COMMAND OpenBusMapTrafficRuntimeProbe --opposite-lanes)
add_test(NAME OpenBusMapTrafficCloseFollowerProbe
    COMMAND OpenBusMapTrafficRuntimeProbe --close-follower)
add_test(NAME OpenBusMapTrafficSimultaneousPointMergeProbe
    COMMAND OpenBusMapTrafficRuntimeProbe --simultaneous-point-merge)
add_test(NAME OpenBusMapTrafficSimultaneousPointMergeReversedProbe
    COMMAND OpenBusMapTrafficRuntimeProbe --simultaneous-point-merge-reversed)
add_test(NAME OpenBusMapTrafficLowSpeedStopProbe
    COMMAND OpenBusMapTrafficRuntimeProbe --low-speed-stop)
add_test(NAME OpenBusMapPassengerServiceProbe
    COMMAND OpenBusMapTrafficRuntimeProbe --passenger-service)

# Audio
openbus_add_probe(OpenBusSoundEngineProbe SoundEngineProbe.cpp LIBS openbus_audio)
set_tests_properties(OpenBusSoundEngineProbe PROPERTIES ENVIRONMENT "OPENBUS_LOG_LEVEL=INFO")
openbus_add_probe(OpenBusPassengerStepSoundRuntimeProbe PassengerStepSoundRuntimeProbe.cpp
    LIBS openbus_audio openbus_core)
target_sources(OpenBusPassengerStepSoundRuntimeProbe PRIVATE
    "${OPENBUS_SOURCE_ROOT}/app/traffic/PassengerStepSoundRuntime.cpp")
target_include_directories(OpenBusPassengerStepSoundRuntimeProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
openbus_add_probe(OpenBusAudioFailureRecoveryProbe AudioFailureRecoveryProbe.cpp
    LIBS openbus_audio NO_TEST)
add_test(NAME OpenBusAudioFailureRecoveryProbe COMMAND OpenBusAudioFailureRecoveryProbe)
set_tests_properties(OpenBusAudioFailureRecoveryProbe PROPERTIES
    ENVIRONMENT "ALSOFT_DRIVERS=null;OPENBUS_LOG_LEVEL=WARNING" SKIP_RETURN_CODE 77)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    openbus_add_probe(OpenBusAudioAvailabilityProbe AudioAvailabilityProbe.cpp
        LIBS openbus_audio NO_TEST)
    add_test(NAME OpenBusAudioAvailabilityProbe.available
        COMMAND OpenBusAudioAvailabilityProbe available)
    set_tests_properties(OpenBusAudioAvailabilityProbe.available
        PROPERTIES ENVIRONMENT "ALSOFT_DRIVERS=null")
    add_test(NAME OpenBusAudioAvailabilityProbe.unavailable
        COMMAND OpenBusAudioAvailabilityProbe unavailable)
    set_tests_properties(OpenBusAudioAvailabilityProbe.unavailable
        PROPERTIES ENVIRONMENT "ALSOFT_DRIVERS=openbus-invalid-driver")
endif()

# Scripting
openbus_add_probe(OpenBusScriptSchedulerProbe ScriptSchedulerProbe.cpp LIBS openbus_core)
foreach(probe IN ITEMS ScriptTextureRuntimeProbe MapPlacementLabelProbe ScriptInputRuntimeProbe)
    openbus_add_probe(OpenBus${probe} ${probe}.cpp LIBS openbus_scripting openbus_osc)
    openbus_copy_lua_runtime(OpenBus${probe})
endforeach()
openbus_add_probe(OpenBusVehicleDisplayIntegrationProbe VehicleDisplayIntegrationProbe.cpp
    LIBS openbus_config openbus_scripting openbus_osc)
openbus_copy_lua_runtime(OpenBusVehicleDisplayIntegrationProbe)
target_link_libraries(OpenBusMapPlacementLabelProbe PRIVATE openbus_map)

# Render (header-only probes need only the include root)
openbus_add_probe(OpenBusCustomWeatherUiProbe CustomWeatherUiProbe.cpp
    LIBS openbus_imgui_core openbus_core)
target_sources(OpenBusCustomWeatherUiProbe PRIVATE "${OPENBUS_SOURCE_ROOT}/app/weather/CustomWeatherUi.cpp")
target_include_directories(OpenBusCustomWeatherUiProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
openbus_add_probe(OpenBusSurfaceWeatherUiProbe SurfaceWeatherUiProbe.cpp
    LIBS openbus_imgui_core openbus_core openbus_physics)
target_sources(OpenBusSurfaceWeatherUiProbe PRIVATE "${OPENBUS_SOURCE_ROOT}/app/weather/CustomWeatherUi.cpp")
target_include_directories(OpenBusSurfaceWeatherUiProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
openbus_add_probe(OpenBusMetarStationUiProbe MetarStationUiProbe.cpp LIBS openbus_core openbus_imgui_core)
target_sources(OpenBusMetarStationUiProbe PRIVATE "${OPENBUS_SOURCE_ROOT}/app/weather/MetarStationUi.cpp")
target_include_directories(OpenBusMetarStationUiProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
openbus_add_probe(OpenBusCameraMathProbe CameraMathProbe.cpp
    LIBS openbus_camera openbus_human_geometry)
openbus_add_probe(OpenBusPaniniProjectionProbe PaniniProjectionProbe.cpp LIBS openbus_camera)
if(OPENBUS_BUILD_DILIGENT_RENDERER)
    openbus_add_probe(OpenBusDiligentMipCancellationProbe DiligentMipCancellationProbe.cpp
        LIBS openbus_diligent_render)
    target_sources(OpenBusDiligentMipCancellationProbe PRIVATE
        "${OPENBUS_SOURCE_ROOT}/render/diligent/DiligentTexture2D.cpp")
    target_compile_definitions(OpenBusDiligentMipCancellationProbe PRIVATE
        OPENBUS_MIP_CANCELLATION_PROBE_HOOKS)
    openbus_add_probe(OpenBusDiligentSceneLightingProbe DiligentSceneLightingProbe.cpp
        LIBS openbus_diligent_render openbus_render)
    target_include_directories(OpenBusDiligentSceneLightingProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
    openbus_add_probe(OpenBusDiligentMapSceneryPassProbe DiligentMapSceneryPassProbe.cpp
        LIBS openbus_diligent_render openbus_diligent_ui openbus_render)
    target_include_directories(OpenBusDiligentMapSceneryPassProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
    openbus_add_probe(OpenBusVehicleWindshieldRainProbe VehicleWindshieldRainProbe.cpp
        LIBS openbus_diligent_app)
    target_sources(OpenBusVehicleWindshieldRainProbe PRIVATE
        "${OPENBUS_SOURCE_ROOT}/app/vehicle/VehicleWindshieldRain.cpp")
    openbus_add_probe(OpenBusDiligentVehicleScriptTextureProbe
        DiligentVehicleScriptTextureProbe.cpp LIBS openbus_diligent_app)
    openbus_add_probe(OpenBusDiligentHumanPlacementProbe
        DiligentHumanPlacementProbe.cpp LIBS openbus_diligent_app)
    set_tests_properties(OpenBusDiligentHumanPlacementProbe PROPERTIES SKIP_RETURN_CODE 77)
    openbus_add_probe(OpenBusDiligentVehicleInteriorLightControllerProbe
        DiligentVehicleInteriorLightControllerProbe.cpp
        LIBS openbus_diligent_app openbus_scripting openbus_osc)
    openbus_copy_lua_runtime(OpenBusDiligentVehicleInteriorLightControllerProbe)
    openbus_add_probe(OpenBusDiligentTextureDetailLodBiasProbe
        DiligentTextureDetailLodBiasProbe.cpp LIBS openbus_diligent_app)
    target_sources(OpenBusDiligentTextureDetailLodBiasProbe PRIVATE
        DiligentTextureDetailLodBiasRendering.cpp
        DiligentColorPresent.cpp)
    target_include_directories(OpenBusDiligentTextureDetailLodBiasProbe PRIVATE
        "${OPENBUS_SOURCE_ROOT}")
    set_tests_properties(OpenBusDiligentTextureDetailLodBiasProbe PROPERTIES
        SKIP_RETURN_CODE 77)
    openbus_add_probe(OpenBusDiligentWeatherRenderingProbe
        DiligentWeatherRenderingProbe.cpp LIBS openbus_diligent_app)
    target_include_directories(OpenBusDiligentWeatherRenderingProbe PRIVATE
        "${OPENBUS_SOURCE_ROOT}")
    set_tests_properties(OpenBusDiligentWeatherRenderingProbe PROPERTIES
        SKIP_RETURN_CODE 77)
    openbus_add_probe(OpenBusDiligentImGuiScaleProbe
        DiligentImGuiScaleProbe.cpp LIBS openbus_diligent_app)
    target_include_directories(OpenBusDiligentImGuiScaleProbe PRIVATE
        "${OPENBUS_SOURCE_ROOT}")
    set_tests_properties(OpenBusDiligentImGuiScaleProbe PROPERTIES
        SKIP_RETURN_CODE 77)
endif()
openbus_add_probe(OpenBusGraphicsPreferencesProbe GraphicsPreferencesProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusUiScaleProbe UiScaleProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusMotionDataProbe MotionDataProbe.cpp LIBS openbus_motion_data)
openbus_add_probe(OpenBusTemporalUpscalingProbe TemporalUpscalingProbe.cpp
    LIBS openbus_motion_data openbus_camera)
openbus_add_probe(OpenBusHumanGaitProbe HumanGaitProbe.cpp LIBS openbus_human_geometry)
openbus_add_probe(OpenBusAssetRequestManagerProbe AssetRequestManagerProbe.cpp
    LIBS openbus_render)
set_tests_properties(OpenBusAssetRequestManagerProbe PROPERTIES
    ENVIRONMENT "OPENBUS_ASSET_WORKERS=;OPENBUS_OBJ_WORKERS=24")
openbus_add_probe(OpenBusReflectionSettingsProbe ReflectionSettingsProbe.cpp
    LIBS openbus_render NO_TEST)
foreach(mode IN ITEMS default enabled disabled)
    add_test(NAME OpenBusReflectionSettingsProbe.${mode}
        COMMAND OpenBusReflectionSettingsProbe ${mode})
endforeach()
foreach(mode IN ITEMS valid invalid unset)
    add_test(NAME OpenBusReflectionSettingsProbe.overrides-${mode}
        COMMAND OpenBusReflectionSettingsProbe overrides ${mode})
endforeach()
add_test(NAME OpenBusReflectionSettingsProbe.ambient-default
    COMMAND OpenBusReflectionSettingsProbe ambient unset 0.25)
add_test(NAME OpenBusReflectionSettingsProbe.ambient-zero
    COMMAND OpenBusReflectionSettingsProbe ambient 0 0)
add_test(NAME OpenBusReflectionSettingsProbe.ambient-one
    COMMAND OpenBusReflectionSettingsProbe ambient 1 1)
add_test(NAME OpenBusReflectionSettingsProbe.ambient-fraction
    COMMAND OpenBusReflectionSettingsProbe ambient 0.625 0.625)
add_test(NAME OpenBusReflectionSettingsProbe.ambient-invalid-token
    COMMAND OpenBusReflectionSettingsProbe ambient invalid 0.25)
add_test(NAME OpenBusReflectionSettingsProbe.ambient-trailing-data
    COMMAND OpenBusReflectionSettingsProbe ambient 0.5x 0.25)
add_test(NAME OpenBusReflectionSettingsProbe.ambient-not-finite
    COMMAND OpenBusReflectionSettingsProbe ambient nan 0.25)
add_test(NAME OpenBusReflectionSettingsProbe.ambient-below-range
    COMMAND OpenBusReflectionSettingsProbe ambient -0.01 0.25)
add_test(NAME OpenBusReflectionSettingsProbe.ambient-above-range
    COMMAND OpenBusReflectionSettingsProbe ambient 1.01 0.25)
openbus_add_probe(OpenBusViewpointProbe ViewpointProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusVehicleDrawSortingProbe VehicleDrawSortingProbe.cpp
    LIBS openbus_render)
openbus_add_probe(OpenBusVehiclePartLoadingProbe VehiclePartLoadingProbe.cpp
    LIBS openbus_render)
openbus_add_probe(OpenBusVehicleOpaqueBatchMergeProbe VehicleOpaqueBatchMergeProbe.cpp
    LIBS openbus_render openbus_audio openbus_scripting OpenBus::GLFW)
openbus_add_probe(OpenBusVehiclePassengerRequestProbe VehiclePassengerRequestProbe.cpp
    LIBS openbus_core)
openbus_add_probe(OpenBusVehicleMaterialSelectionProbe VehicleMaterialSelectionProbe.cpp
    LIBS openbus_render)
if(WIN32)
    find_program(OPENBUS_POWERSHELL_EXECUTABLE NAMES pwsh powershell)
    if(OPENBUS_POWERSHELL_EXECUTABLE)
        add_test(NAME OpenBusLoadingBenchmarkProbe
            COMMAND "${OPENBUS_POWERSHELL_EXECUTABLE}" -NoProfile -File
                "${CMAKE_CURRENT_SOURCE_DIR}/BenchmarkLoadingProbe.ps1")
    endif()
endif()

get_property(probeTargets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
add_custom_target(check-probes
    COMMAND "${CMAKE_CTEST_COMMAND}" --test-dir "${PROJECT_BINARY_DIR}"
        -C "$<CONFIG>" --output-on-failure
    DEPENDS ${probeTargets}
    USES_TERMINAL
    VERBATIM
)
