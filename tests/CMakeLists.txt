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
openbus_add_probe(OpenBusFrameTimingProbe FrameTimingProbe.cpp LIBS openbus_core)
target_sources(OpenBusFrameTimingProbe PRIVATE "${OPENBUS_SOURCE_ROOT}/app/FrameTiming.cpp")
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
set_tests_properties(OpenBusLoggerProbe.write-failure PROPERTIES SKIP_RETURN_CODE 77)
openbus_add_probe(OpenBusVariablesProbe VariablesProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusSolarLightingProbe SolarLightingProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusWeatherEnvironmentProbe WeatherEnvironmentProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusWeatherSelectionProbe WeatherSelectionProbe.cpp LIBS openbus_core
    ARGS "${OPENBUS_SOURCE_ROOT}/metar/metar_station_details.csv")
openbus_add_probe(OpenBusActiveMetarStationsProbe ActiveMetarStationsProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusWeatherPresetProbe WeatherPresetProbe.cpp LIBS openbus_config
    ARGS "${OPENBUS_FIXTURES}/weather")
openbus_add_probe(OpenBusMetarProbe MetarProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusMetarNoaaProbe MetarNoaaProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusConfigurationParserProbe ConfigurationParserProbe.cpp
    LIBS openbus_config)
openbus_add_probe(OpenBusSceneryObjectConfigProbe SceneryObjectConfigProbe.cpp
    LIBS openbus_config openbus_map)
openbus_add_probe(OpenBusModelConfigProbe ModelConfigProbe.cpp LIBS openbus_config openbus_osc)
add_test(NAME OpenBusModelLogRegressionProbe COMMAND OpenBusModelConfigProbe --log-regression)
openbus_add_probe(OpenBusWavPcmProbe WavPcmProbe.cpp LIBS openbus_audio)
openbus_add_probe(OpenBusVehicleConfigProbe VehicleConfigProbe.cpp
    LIBS openbus_config openbus_osc openbus_physics)
openbus_add_probe(OpenBusBusOverridesProbe BusOverridesProbe.cpp
    LIBS openbus_bus_overrides)
openbus_add_probe(OpenBusVehicleControlCableProbe VehicleControlCableProbe.cpp
    LIBS openbus_core)
openbus_add_probe(OpenBusVehicleCatalogProbe VehicleCatalogProbe.cpp LIBS openbus_config)
openbus_add_probe(OpenBusAiSpotlightSchedulerProbe AiSpotlightSchedulerProbe.cpp)
target_include_directories(OpenBusAiSpotlightSchedulerProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
openbus_add_probe(OpenBusSpotlightShadowSchedulingProbe SpotlightShadowSchedulingProbe.cpp)
target_include_directories(OpenBusSpotlightShadowSchedulingProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
openbus_add_probe(OpenBusVehicleSpotlightTileMaskProbe VehicleSpotlightTileMaskProbe.cpp)
target_include_directories(OpenBusVehicleSpotlightTileMaskProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
openbus_add_probe(OpenBusMapLightTileBoundsProbe MapLightTileBoundsProbe.cpp)
target_include_directories(OpenBusMapLightTileBoundsProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
add_test(NAME OpenBusMaterialRenderingProbe.gpu-map-tile-image
    COMMAND OpenBusMaterialRenderingProbe --gpu-map-tile-image)
set_tests_properties(OpenBusMaterialRenderingProbe.gpu-map-tile-image PROPERTIES
    ENVIRONMENT "OPENBUS_MAP_LIGHT_GPU_CULLING=1" SKIP_RETURN_CODE 77)
add_test(NAME OpenBusMaterialRenderingProbe.gpu-map-and-spotlight
    COMMAND OpenBusMaterialRenderingProbe --gpu-map-tile-image)
set_tests_properties(OpenBusMaterialRenderingProbe.gpu-map-and-spotlight PROPERTIES
    ENVIRONMENT "OPENBUS_MAP_LIGHT_GPU_CULLING=1;OPENBUS_VEHICLE_SPOTLIGHT_TILE_CULLING=1;OPENBUS_VEHICLE_SPOTLIGHT_GPU_CULLING=1"
    SKIP_RETURN_CODE 77)
add_test(NAME OpenBusMaterialRenderingProbe.gpu-map-occupancy
    COMMAND OpenBusMaterialRenderingProbe --gpu-map-tile-image)
set_tests_properties(OpenBusMaterialRenderingProbe.gpu-map-occupancy PROPERTIES
    ENVIRONMENT "OPENBUS_MAP_LIGHT_GPU_CULLING=1;OPENBUS_GPU_TIMING=1"
    SKIP_RETURN_CODE 77)
add_test(NAME OpenBusMaterialRenderingProbe.gpu-map-tile-fallback
    COMMAND OpenBusMaterialRenderingProbe --gpu-map-tile-fallback)
set_tests_properties(OpenBusMaterialRenderingProbe.gpu-map-tile-fallback PROPERTIES
    ENVIRONMENT "OPENBUS_MAP_LIGHT_GPU_CULLING=1" SKIP_RETURN_CODE 77)
add_test(NAME OpenBusMaterialRenderingProbe.gpu-map-tile-vertex-fallback
    COMMAND OpenBusMaterialRenderingProbe --gpu-map-tile-vertex-fallback)
set_tests_properties(OpenBusMaterialRenderingProbe.gpu-map-tile-vertex-fallback PROPERTIES
    ENVIRONMENT "OPENBUS_MAP_LIGHT_GPU_CULLING=1;OPENBUS_MAP_LIGHT_VERTEX_EVALUATION=1"
    SKIP_RETURN_CODE 77)
openbus_add_probe(OpenBusSpotlightShadowAtlasProbe SpotlightShadowAtlasProbe.cpp
    LIBS openbus_render_legacy_gl OpenBus::GLFW)
set_tests_properties(OpenBusSpotlightShadowAtlasProbe PROPERTIES SKIP_RETURN_CODE 77)
openbus_add_probe(OpenBusSpotlightShadowCameraProbe SpotlightShadowCameraProbe.cpp
    LIBS openbus_render_legacy_gl)
add_executable(OpenBusVehiclePreferencesProbe VehiclePreferencesProbe.cpp
    "${OPENBUS_SOURCE_ROOT}/app/vehicle/VehiclePreferences.cpp")
target_include_directories(OpenBusVehiclePreferencesProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
target_link_libraries(OpenBusVehiclePreferencesProbe PRIVATE openbus_core)
add_test(NAME OpenBusVehiclePreferencesProbe COMMAND OpenBusVehiclePreferencesProbe)
add_executable(OpenBusVehicleDefinitionProbe VehicleDefinitionProbe.cpp
    "${OPENBUS_SOURCE_ROOT}/app/vehicle/VehicleDefinition.cpp")
target_include_directories(OpenBusVehicleDefinitionProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
target_link_libraries(OpenBusVehicleDefinitionProbe PRIVATE openbus_config openbus_core
    openbus_render_legacy_gl)
add_test(NAME OpenBusVehicleDefinitionProbe COMMAND OpenBusVehicleDefinitionProbe)
openbus_add_probe(OpenBusHumanConfigProbe HumanConfigLoaderProbe.cpp
    LIBS openbus_config
    ARGS "${OPENBUS_FIXTURES}/human_driver.hum")
openbus_add_probe(OpenBusHumanSkinningProbe HumanSkinningProbe.cpp LIBS openbus_human_geometry)

# Input
openbus_add_probe(OpenBusScopedSwapIntervalProbe ScopedSwapIntervalProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusVehicleInputBindingsProbe VehicleInputBindingsProbe.cpp
    LIBS openbus_input)

# Assets
openbus_add_probe(OpenBusTextureLoaderProbe TextureLoaderProbe.cpp LIBS openbus_assets)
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
# Exercise text-X geometry parsing without requiring an OpenGL context.
openbus_add_probe(OpenBusXLoaderProbe XLoaderProbe.cpp LIBS openbus_assets ZLIB::ZLIB
    ARGS "${OPENBUS_FIXTURES}/scenery_text_mesh.x")

# Physics
openbus_add_probe(OpenBusOnFootMovementProbe OnFootMovementProbe.cpp LIBS openbus_physics)
openbus_add_probe(OpenBusPhysicsProbe BusSimulationSteeringProbe.cpp LIBS openbus_physics)
openbus_add_probe(OpenBusStabilityProbe BusSimulationStabilityProbe.cpp LIBS openbus_physics)
openbus_add_probe(OpenBusPhysicsStressProbe BusSimulationStressProbe.cpp
    LIBS openbus_physics openbus_render_legacy_gl)
openbus_add_probe(OpenBusPhysicsContactProbe BusSimulationContactProbe.cpp LIBS openbus_physics)
openbus_add_probe(OpenBusRoadFeaturesProbe RoadFeaturesProbe.cpp LIBS openbus_physics)
openbus_add_probe(OpenBusBusConfigurationCollisionProbe BusConfigurationCollisionProbe.cpp
    LIBS openbus_physics)
openbus_add_probe(OpenBusArticulatedConfigurationProbe ArticulatedConfigurationProbe.cpp
    LIBS openbus_physics)
openbus_add_probe(OpenBusArticulatedStepProbe BusSimulationArticulatedStepProbe.cpp
    LIBS openbus_physics)

# Map
openbus_add_probe(OpenBusMapConfigProbe MapConfigLoaderProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusMapAssetValidationProbe MapAssetValidationProbe.cpp LIBS openbus_map)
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
openbus_add_probe(OpenBusSceneryMaterialRuntimeProbe SceneryMaterialRuntimeProbe.cpp
    LIBS openbus_map)
openbus_add_probe(OpenBusMapCollisionBuilderProbe MapCollisionBuilderProbe.cpp LIBS openbus_map)
openbus_add_probe(OpenBusMapCollisionStreamerProbe MapCollisionStreamerProbe.cpp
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
target_sources(OpenBusMapTrafficRuntimeProbe PRIVATE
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
    "${OPENBUS_SOURCE_ROOT}/app/MapTrafficWorker.cpp")
target_include_directories(OpenBusMapTrafficWorkerProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
target_link_libraries(OpenBusMapTrafficWorkerProbe PRIVATE openbus_map)
add_test(NAME OpenBusMapTrafficWorkerProbe COMMAND OpenBusMapTrafficWorkerProbe)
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
add_test(NAME OpenBusMapTrafficLowSpeedStopProbe
    COMMAND OpenBusMapTrafficRuntimeProbe --low-speed-stop)
add_test(NAME OpenBusMapPassengerServiceProbe
    COMMAND OpenBusMapTrafficRuntimeProbe --passenger-service)

# Audio
openbus_add_probe(OpenBusSoundEngineProbe SoundEngineProbe.cpp LIBS openbus_audio)
set_tests_properties(OpenBusSoundEngineProbe PROPERTIES ENVIRONMENT "OPENBUS_LOG_LEVEL=INFO")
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
target_link_libraries(OpenBusMapPlacementLabelProbe PRIVATE openbus_map)

# Render (header-only probes need only the include root)
openbus_add_probe(OpenBusImGuiLayerProbe ImGuiLayerProbe.cpp LIBS openbus_imgui)
target_sources(OpenBusImGuiLayerProbe PRIVATE "${OPENBUS_SOURCE_ROOT}/app/ImGuiLayer.cpp")
target_include_directories(OpenBusImGuiLayerProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
set_tests_properties(OpenBusImGuiLayerProbe PROPERTIES SKIP_RETURN_CODE 77)
openbus_add_probe(OpenBusCustomWeatherUiProbe CustomWeatherUiProbe.cpp LIBS openbus_imgui openbus_core)
target_sources(OpenBusCustomWeatherUiProbe PRIVATE "${OPENBUS_SOURCE_ROOT}/app/CustomWeatherUi.cpp")
target_include_directories(OpenBusCustomWeatherUiProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
openbus_add_probe(OpenBusSurfaceWeatherUiProbe SurfaceWeatherUiProbe.cpp
    LIBS openbus_imgui openbus_core openbus_physics)
target_sources(OpenBusSurfaceWeatherUiProbe PRIVATE "${OPENBUS_SOURCE_ROOT}/app/CustomWeatherUi.cpp")
target_include_directories(OpenBusSurfaceWeatherUiProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
openbus_add_probe(OpenBusMetarStationUiProbe MetarStationUiProbe.cpp LIBS openbus_imgui)
target_sources(OpenBusMetarStationUiProbe PRIVATE "${OPENBUS_SOURCE_ROOT}/app/MetarStationUi.cpp")
target_include_directories(OpenBusMetarStationUiProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
openbus_add_probe(OpenBusCameraMathProbe CameraMathProbe.cpp LIBS openbus_render_legacy_gl)
if(OPENBUS_BUILD_DILIGENT_RENDERER)
    openbus_add_probe(OpenBusDiligentSceneLightingProbe DiligentSceneLightingProbe.cpp
        LIBS openbus_diligent_render openbus_render)
    target_include_directories(OpenBusDiligentSceneLightingProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")
endif()
openbus_add_probe(OpenBusGraphicsPreferencesProbe GraphicsPreferencesProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusMotionDataProbe MotionDataProbe.cpp LIBS openbus_motion_data)
openbus_add_probe(OpenBusMotionDataGpuProbe MotionDataGpuProbe.cpp LIBS openbus_render_legacy_gl)
set_tests_properties(OpenBusMotionDataGpuProbe PROPERTIES SKIP_RETURN_CODE 77)
openbus_add_probe(OpenBusHumanGaitProbe HumanGaitProbe.cpp LIBS openbus_render_legacy_gl)
openbus_add_probe(OpenBusAssetRequestManagerProbe AssetRequestManagerProbe.cpp
    LIBS openbus_render_legacy_gl)
openbus_add_probe(OpenBusReflectionSettingsProbe ReflectionSettingsProbe.cpp
    LIBS openbus_render_legacy_gl NO_TEST)
foreach(mode IN ITEMS default enabled disabled)
    add_test(NAME OpenBusReflectionSettingsProbe.${mode}
        COMMAND OpenBusReflectionSettingsProbe ${mode})
endforeach()
openbus_add_probe(OpenBusComputeCullingProbe ComputeCullingProbe.cpp
    LIBS openbus_render_legacy_gl)
add_test(NAME OpenBusComputeCullingGpuProbe COMMAND OpenBusComputeCullingProbe --gpu)
set_tests_properties(OpenBusComputeCullingGpuProbe PROPERTIES SKIP_RETURN_CODE 77)
openbus_add_probe(OpenBusViewpointProbe ViewpointProbe.cpp LIBS openbus_core)
openbus_add_probe(OpenBusMaterialRenderingProbe MaterialRenderingProbe.cpp
    LIBS openbus_render_legacy_gl)
openbus_add_probe(OpenBusCloudRenderingProbe CloudRenderingProbe.cpp
    LIBS openbus_render_legacy_gl)
set_tests_properties(OpenBusCloudRenderingProbe PROPERTIES SKIP_RETURN_CODE 77)
openbus_add_probe(OpenBusPrecipitationRenderingProbe PrecipitationRenderingProbe.cpp
    LIBS openbus_render_legacy_gl)
set_tests_properties(OpenBusPrecipitationRenderingProbe PROPERTIES SKIP_RETURN_CODE 77)
openbus_add_probe(OpenBusMapTextureScaleProbe MapTextureScaleProbe.cpp
    LIBS openbus_render_legacy_gl)
set_tests_properties(OpenBusMapTextureScaleProbe PROPERTIES SKIP_RETURN_CODE 77)
openbus_add_probe(OpenBusMapOcclusionRenderingProbe MapOcclusionRenderingProbe.cpp
    LIBS openbus_render_legacy_gl)
set_tests_properties(OpenBusMapOcclusionRenderingProbe PROPERTIES SKIP_RETURN_CODE 77)
openbus_add_probe(OpenBusMapTrafficLightRenderingProbe MapTrafficLightRenderingProbe.cpp
    LIBS openbus_render_legacy_gl)
openbus_add_probe(OpenBusMapSceneryTexcoordRenderingProbe MapSceneryTexcoordRenderingProbe.cpp
    LIBS openbus_render_legacy_gl NO_TEST)
add_test(NAME OpenBusHumanSkinningRenderingProbe
    COMMAND OpenBusMapSceneryTexcoordRenderingProbe --human-skinning)
set_tests_properties(OpenBusHumanSkinningRenderingProbe PROPERTIES SKIP_RETURN_CODE 77)
foreach(backend IN ITEMS cpu compute-indirect)
    add_test(NAME OpenBusMapSceneryTexcoordRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe)
    add_test(NAME OpenBusMapSceneryLightmapRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --lightmap)
    add_test(NAME OpenBusMapSceneryBumpmapRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --bumpmap)
    add_test(NAME OpenBusMapSceneryEnvironmentRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --envmap)
    add_test(NAME OpenBusMapSceneryNightmapRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --nightmap)
    add_test(NAME OpenBusMapSceneryItemLightmapRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --item-lightmap)
    add_test(NAME OpenBusMapSceneryNormalsRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --normals)
    add_test(NAME OpenBusMapSceneryCutoutRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --cutout)
    add_test(NAME OpenBusMapTreeSeasonRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --tree-season)
    add_test(NAME OpenBusMapScenerySeasonRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --mesh-season)
    add_test(NAME OpenBusMapWaterCornerRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --water-corners)
    add_test(NAME OpenBusMapSplineLabelsRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --spline-labels)
    add_test(NAME OpenBusMapRoadWeatherRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --road-weather)
    add_test(NAME OpenBusMapTerrainWeatherRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --terrain-weather)
    add_test(NAME OpenBusMapSplineTextRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --spline-text)
    add_test(NAME OpenBusMapSplineOwnershipRenderingProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --spline-ownership)
    add_test(NAME OpenBusMapSplineDependencyProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --spline-dependencies)
    add_test(NAME OpenBusMapSplineHumanDependencyProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --spline-human-dependencies)
    add_test(NAME OpenBusMapStreamingResidencyProbe.${backend}
        COMMAND OpenBusMapSceneryTexcoordRenderingProbe --streaming-residency)
    set_tests_properties(OpenBusMapSceneryTexcoordRenderingProbe.${backend}
        OpenBusMapSceneryLightmapRenderingProbe.${backend}
        OpenBusMapSceneryBumpmapRenderingProbe.${backend}
        OpenBusMapSceneryEnvironmentRenderingProbe.${backend}
        OpenBusMapSceneryNightmapRenderingProbe.${backend}
        OpenBusMapSceneryItemLightmapRenderingProbe.${backend}
        OpenBusMapSceneryNormalsRenderingProbe.${backend}
        OpenBusMapSceneryCutoutRenderingProbe.${backend}
        OpenBusMapTreeSeasonRenderingProbe.${backend}
        OpenBusMapScenerySeasonRenderingProbe.${backend}
        OpenBusMapWaterCornerRenderingProbe.${backend}
        OpenBusMapSplineLabelsRenderingProbe.${backend}
        OpenBusMapRoadWeatherRenderingProbe.${backend}
        OpenBusMapTerrainWeatherRenderingProbe.${backend}
        OpenBusMapSplineTextRenderingProbe.${backend}
        OpenBusMapSplineOwnershipRenderingProbe.${backend}
        OpenBusMapSplineDependencyProbe.${backend}
        OpenBusMapSplineHumanDependencyProbe.${backend}
        OpenBusMapStreamingResidencyProbe.${backend}
        PROPERTIES SKIP_RETURN_CODE 77
        ENVIRONMENT "OPENBUS_SCRIPT_BACKEND=native;OPENBUS_CULLING_BACKEND=${backend};OPENBUS_MIN_OBJECT_SIZE_MAIN_VIEW_PERCENT=0;OPENBUS_MIN_OBJECT_SIZE_MIRRORS_PERCENT=0")
endforeach()
add_test(NAME OpenBusMapTrafficLightRenderingProbe.conditional
    COMMAND OpenBusMapTrafficLightRenderingProbe --conditional)
add_test(NAME OpenBusMapUnreferencedAttachmentTrafficPathProbe
    COMMAND OpenBusMapTrafficLightRenderingProbe --attachment-path)
add_test(NAME OpenBusMapRoadRenderingScreenshotProbe
    COMMAND OpenBusMapTrafficLightRenderingProbe --map-road-screenshot
        "${CMAKE_CURRENT_BINARY_DIR}/MapRoadLinkedBoundary.png")
set_tests_properties(OpenBusMapTrafficLightRenderingProbe
    OpenBusMapTrafficLightRenderingProbe.conditional PROPERTIES
    SKIP_RETURN_CODE 77
    ENVIRONMENT "OPENBUS_SCRIPT_BACKEND=native;OPENBUS_CULLING_BACKEND=cpu;OPENBUS_MIN_OBJECT_SIZE_MAIN_VIEW_PERCENT=0;OPENBUS_MIN_OBJECT_SIZE_MIRRORS_PERCENT=0")
set_tests_properties(OpenBusMapUnreferencedAttachmentTrafficPathProbe
    OpenBusMapRoadRenderingScreenshotProbe PROPERTIES
    SKIP_RETURN_CODE 77
    ENVIRONMENT "OPENBUS_SCRIPT_BACKEND=native;OPENBUS_CULLING_BACKEND=cpu;OPENBUS_MIN_OBJECT_SIZE_MAIN_VIEW_PERCENT=0;OPENBUS_MIN_OBJECT_SIZE_MIRRORS_PERCENT=0")
foreach(backend IN ITEMS cpu compute-indirect)
    foreach(mode IN ITEMS ordinary conditional)
        if(mode STREQUAL "conditional")
            add_test(NAME OpenBusMapTrafficLightRenderingProbe.${backend}.${mode}
                COMMAND OpenBusMapTrafficLightRenderingProbe --conditional)
        else()
            add_test(NAME OpenBusMapTrafficLightRenderingProbe.${backend}.${mode}
                COMMAND OpenBusMapTrafficLightRenderingProbe)
        endif()
        set_tests_properties(OpenBusMapTrafficLightRenderingProbe.${backend}.${mode}
            PROPERTIES SKIP_RETURN_CODE 77
            ENVIRONMENT "OPENBUS_SCRIPT_BACKEND=native;OPENBUS_CULLING_BACKEND=${backend};OPENBUS_OCCLUSION_CULLING=queries;OPENBUS_OCCLUSION_TRANSPARENT=1;OPENBUS_OCCLUSION_MAP_GEOMETRY=1;OPENBUS_MIN_OBJECT_SIZE_MAIN_VIEW_PERCENT=0;OPENBUS_MIN_OBJECT_SIZE_MIRRORS_PERCENT=0")
    endforeach()
endforeach()
set_tests_properties(OpenBusMaterialRenderingProbe PROPERTIES
    SKIP_RETURN_CODE 77
    ENVIRONMENT "OPENBUS_REFLECTION_SIZE=1024;OPENBUS_REFLECTION_INTERVAL=1;OPENBUS_REFLECTION_MAX_FPS=0;OPENBUS_MAP_LIGHT_LIMIT=250;OPENBUS_VEHICLE_SPOTLIGHT_LIMIT=250;OPENBUS_REFLECTION_AMBIENT_FLOOR=0.25")
add_test(NAME OpenBusMaterialRenderingProbe.reflection-ambient-zero
    COMMAND OpenBusMaterialRenderingProbe)
set_tests_properties(OpenBusMaterialRenderingProbe.reflection-ambient-zero PROPERTIES
    SKIP_RETURN_CODE 77
    ENVIRONMENT "OPENBUS_REFLECTION_SIZE=1024;OPENBUS_REFLECTION_INTERVAL=1;OPENBUS_REFLECTION_MAX_FPS=0;OPENBUS_MAP_LIGHT_LIMIT=250;OPENBUS_VEHICLE_SPOTLIGHT_LIMIT=250;OPENBUS_REFLECTION_AMBIENT_FLOOR=0")
add_test(NAME OpenBusMaterialRenderingProbe.vertex-map-lighting
    COMMAND OpenBusMaterialRenderingProbe)
set_tests_properties(OpenBusMaterialRenderingProbe.vertex-map-lighting PROPERTIES
    SKIP_RETURN_CODE 77
    ENVIRONMENT "OPENBUS_REFLECTION_SIZE=1024;OPENBUS_REFLECTION_INTERVAL=1;OPENBUS_REFLECTION_MAX_FPS=0;OPENBUS_MAP_LIGHT_LIMIT=250;OPENBUS_VEHICLE_SPOTLIGHT_LIMIT=250;OPENBUS_REFLECTION_AMBIENT_FLOOR=0.25;OPENBUS_MAP_LIGHT_VERTEX_EVALUATION=1")
add_test(NAME OpenBusMaterialRenderingProbe.spotlight-tile-image
    COMMAND OpenBusMaterialRenderingProbe --spotlight-tile-image)
add_test(NAME OpenBusMaterialRenderingProbe.spotlight-shadow-image
    COMMAND OpenBusMaterialRenderingProbe --spotlight-shadow-image)
set_tests_properties(OpenBusMaterialRenderingProbe.spotlight-shadow-image PROPERTIES
    SKIP_RETURN_CODE 77)
add_test(NAME OpenBusMaterialRenderingProbe.spotlight-shadow-tiled-image
    COMMAND OpenBusMaterialRenderingProbe --spotlight-shadow-image)
set_tests_properties(OpenBusMaterialRenderingProbe.spotlight-shadow-tiled-image PROPERTIES
    ENVIRONMENT "OPENBUS_VEHICLE_SPOTLIGHT_TILE_CULLING=1" SKIP_RETURN_CODE 77)
set_tests_properties(OpenBusMaterialRenderingProbe.spotlight-tile-image PROPERTIES
    SKIP_RETURN_CODE 77
    ENVIRONMENT "OPENBUS_VEHICLE_SPOTLIGHT_TILE_CULLING=1;OPENBUS_VEHICLE_SPOTLIGHT_GPU_CULLING=0;OPENBUS_VEHICLE_SPOTLIGHT_LIMIT=250")
add_test(NAME OpenBusMaterialRenderingProbe.large-spotlight-tile-image
    COMMAND ${CMAKE_COMMAND} -E env --unset=OPENBUS_VEHICLE_SPOTLIGHT_LIMIT
        $<TARGET_FILE:OpenBusMaterialRenderingProbe> --large-spotlight-tile-image)
set_tests_properties(OpenBusMaterialRenderingProbe.large-spotlight-tile-image PROPERTIES
    SKIP_RETURN_CODE 77
    ENVIRONMENT "OPENBUS_VEHICLE_SPOTLIGHT_TILE_CULLING=1;OPENBUS_VEHICLE_SPOTLIGHT_GPU_CULLING=0")
add_test(NAME OpenBusMaterialRenderingProbe.gpu-spotlight-tile-image
    COMMAND ${CMAKE_COMMAND} -E env --unset=OPENBUS_VEHICLE_SPOTLIGHT_LIMIT
        $<TARGET_FILE:OpenBusMaterialRenderingProbe> --gpu-spotlight-tile-image)
set_tests_properties(OpenBusMaterialRenderingProbe.gpu-spotlight-tile-image PROPERTIES
    SKIP_RETURN_CODE 77
    ENVIRONMENT "OPENBUS_VEHICLE_SPOTLIGHT_TILE_CULLING=1;OPENBUS_VEHICLE_SPOTLIGHT_GPU_CULLING=1;OPENBUS_GPU_TIMING=1;OPENBUS_GPU_TIMING_SAMPLE_EVERY_N_FRAMES=1")
add_test(NAME OpenBusMaterialRenderingProbe.gpu-spotlight-indirect-image
    COMMAND ${CMAKE_COMMAND} -E env --unset=OPENBUS_VEHICLE_SPOTLIGHT_LIMIT
        $<TARGET_FILE:OpenBusMaterialRenderingProbe> --gpu-spotlight-tile-image)
set_tests_properties(OpenBusMaterialRenderingProbe.gpu-spotlight-indirect-image PROPERTIES
    SKIP_RETURN_CODE 77
    ENVIRONMENT "OPENBUS_VEHICLE_SPOTLIGHT_TILE_CULLING=1;OPENBUS_VEHICLE_SPOTLIGHT_GPU_CULLING=1;OPENBUS_GPU_TIMING=1;OPENBUS_GPU_TIMING_SAMPLE_EVERY_N_FRAMES=1;OPENBUS_CULLING_BACKEND=compute-indirect")
add_test(NAME OpenBusMaterialRenderingProbe.gpu-spotlight-fallback-image
    COMMAND OpenBusMaterialRenderingProbe --gpu-spotlight-fallback-image)
set_tests_properties(OpenBusMaterialRenderingProbe.gpu-spotlight-fallback-image PROPERTIES
    SKIP_RETURN_CODE 77
    ENVIRONMENT "OPENBUS_VEHICLE_SPOTLIGHT_TILE_CULLING=1;OPENBUS_VEHICLE_SPOTLIGHT_GPU_CULLING=1;OPENBUS_VEHICLE_SPOTLIGHT_LIMIT=250")
add_test(NAME OpenBusMaterialRenderingProbe.unlimited
    COMMAND ${CMAKE_COMMAND} -E env --unset=OPENBUS_MAP_LIGHT_LIMIT
        --unset=OPENBUS_VEHICLE_SPOTLIGHT_LIMIT
        $<TARGET_FILE:OpenBusMaterialRenderingProbe>)
add_test(NAME OpenBusMaterialRenderingProbe.large-light-image
    COMMAND ${CMAKE_COMMAND} -E env --unset=OPENBUS_MAP_LIGHT_LIMIT
        --unset=OPENBUS_VEHICLE_SPOTLIGHT_LIMIT
        $<TARGET_FILE:OpenBusMaterialRenderingProbe> --large-light-image)
set_tests_properties(OpenBusMaterialRenderingProbe.large-light-image
    PROPERTIES SKIP_RETURN_CODE 77)
set_tests_properties(OpenBusMaterialRenderingProbe.unlimited PROPERTIES
    SKIP_RETURN_CODE 77
    ENVIRONMENT "OPENBUS_REFLECTION_SIZE=1024;OPENBUS_REFLECTION_INTERVAL=1;OPENBUS_REFLECTION_MAX_FPS=0")
foreach(limit IN ITEMS zero one)
    if(limit STREQUAL "zero")
        set(value 0)
    else()
        set(value 1)
    endif()
    add_test(NAME OpenBusMaterialRenderingProbe.spotlight-limit-${limit}
        COMMAND OpenBusMaterialRenderingProbe --spotlight-limit-${limit})
    set_tests_properties(OpenBusMaterialRenderingProbe.spotlight-limit-${limit} PROPERTIES
        SKIP_RETURN_CODE 77 ENVIRONMENT "OPENBUS_VEHICLE_SPOTLIGHT_LIMIT=${value}")
endforeach()
openbus_add_probe(OpenBusVehicleDrawSortingProbe VehicleDrawSortingProbe.cpp
    LIBS openbus_render_legacy_gl)
openbus_add_probe(OpenBusVehicleIndirectReuseProbe VehicleIndirectReuseProbe.cpp
    LIBS openbus_audio openbus_input openbus_map openbus_physics openbus_render_legacy_gl
    openbus_scripting)
target_sources(OpenBusVehicleIndirectReuseProbe PRIVATE
    "${OPENBUS_SOURCE_ROOT}/app/vehicle/Vehicle.cpp"
    "${OPENBUS_SOURCE_ROOT}/app/vehicle/VehicleAnimation.cpp"
    "${OPENBUS_SOURCE_ROOT}/app/vehicle/VehicleDefinition.cpp"
    "${OPENBUS_SOURCE_ROOT}/app/vehicle/VehicleDraw.cpp"
    "${OPENBUS_SOURCE_ROOT}/app/vehicle/VehicleInteraction.cpp"
    "${OPENBUS_SOURCE_ROOT}/app/vehicle/VehicleMaterials.cpp"
    "${OPENBUS_SOURCE_ROOT}/app/vehicle/VehicleMeshLoading.cpp"
    "${OPENBUS_SOURCE_ROOT}/app/vehicle/VehicleTextures.cpp"
    "${OPENBUS_SOURCE_ROOT}/app/vehicle/VehicleVisibility.cpp")
openbus_copy_lua_runtime(OpenBusVehicleIndirectReuseProbe)
set_tests_properties(OpenBusVehicleIndirectReuseProbe PROPERTIES SKIP_RETURN_CODE 77
    ENVIRONMENT "OPENBUS_REFLECTION_SIZE=64;OPENBUS_REFLECTION_INTERVAL=1;OPENBUS_REFLECTION_MAX_FPS=0;OPENBUS_REFLECTION_TRANSPARENT=1")
add_test(NAME OpenBusVehicleTextureLookupProbe
    COMMAND OpenBusVehicleIndirectReuseProbe --texture-lookup)
add_test(NAME OpenBusVehicleClickableVisibilityProbe
    COMMAND OpenBusVehicleIndirectReuseProbe --clickable-visibility)
set_tests_properties(OpenBusVehicleClickableVisibilityProbe
    PROPERTIES SKIP_RETURN_CODE 77)
add_test(NAME OpenBusVehicleTextureUploadRetryProbe
    COMMAND OpenBusVehicleIndirectReuseProbe --texture-upload-retry)
set_tests_properties(OpenBusVehicleTextureUploadRetryProbe PROPERTIES SKIP_RETURN_CODE 77)
add_test(NAME OpenBusVehicleMaterialItemTextureReloadProbe
    COMMAND OpenBusVehicleIndirectReuseProbe --material-item-texture-reload)
set_tests_properties(OpenBusVehicleMaterialItemTextureReloadProbe
    PROPERTIES SKIP_RETURN_CODE 77)
add_test(NAME OpenBusVehicleInteriorLightControllerProbe
    COMMAND OpenBusVehicleIndirectReuseProbe --interior-light-controller)
set_tests_properties(OpenBusVehicleInteriorLightControllerProbe PROPERTIES
    SKIP_RETURN_CODE 77)
add_test(NAME OpenBusVehicleEnhancedLightBloomProbe
    COMMAND OpenBusVehicleIndirectReuseProbe --enhanced-light-bloom)
set_tests_properties(OpenBusVehicleEnhancedLightBloomProbe PROPERTIES
    SKIP_RETURN_CODE 77)
add_test(NAME OpenBusVehicleEnhancedLightDirectionalProbe
    COMMAND OpenBusVehicleIndirectReuseProbe --enhanced-light-2)
set_tests_properties(OpenBusVehicleEnhancedLightDirectionalProbe PROPERTIES
    SKIP_RETURN_CODE 77)
add_test(NAME OpenBusVehicleCompressedMipmapsProbe
    COMMAND OpenBusVehicleIndirectReuseProbe --compressed-mipmaps)
set_tests_properties(OpenBusVehicleCompressedMipmapsProbe PROPERTIES SKIP_RETURN_CODE 77)
openbus_add_probe(OpenBusVehiclePartLoadingProbe VehiclePartLoadingProbe.cpp
    LIBS openbus_render_legacy_gl)
openbus_add_probe(OpenBusVehiclePassengerRequestProbe VehiclePassengerRequestProbe.cpp
    LIBS openbus_core)
openbus_add_probe(OpenBusVehicleMaterialSelectionProbe VehicleMaterialSelectionProbe.cpp
    LIBS openbus_render_legacy_gl)
openbus_add_probe(OpenBusTextureAddressModeProbe TextureAddressModeProbe.cpp
    LIBS openbus_render_legacy_gl)
openbus_add_probe(OpenBusStaticPrimitiveBufferProbe StaticPrimitiveBufferProbe.cpp)
target_include_directories(OpenBusStaticPrimitiveBufferProbe PRIVATE "${OPENBUS_SOURCE_ROOT}")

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
