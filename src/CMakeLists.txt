# OpenBus module libraries.
#
# Each folder under src/ is a static library with an explicit dependency on the
# modules below it. Includes are rooted at src/ (for example
# "core/Logger.h"), so every module exposes src/ as its public include root.
#
#   core       logging, tracing, variables, shared value types
#   osc        OMSI script (.osc) to Lua converter
#   config     OMSI configuration parsers (.bus/.cfg/.sco/...)
#   assets     mesh/texture decoders and screenshot encoding
#   physics    ODE bus simulation and collision configuration
#   map        map configuration, geometry generation, and collision streaming
#     baking    reusable map bake archive and manifest formats
#     geometry  roads, splines, scenery, surfaces, and water geometry
#     materials scenery material binding and runtime state
#     validation map-asset compatibility and inventory checks
#     environment map-local sky, cloud, and calendar configuration
#     ground    ground-texture tiling and tile sidecar discovery
#     collision scenery indexing, pole collision, road connections, and tile mesh building
#     traffic   AI road/rail traffic routes, schedules, runtime, and density configuration
#       signals traffic light schedules and actor stop decisions
#       geometry articulated vehicle footprints, clearance, and traffic route sampling checks
#       passengers passenger journey search and passenger-service runtime
#       timetable route and timetable path matching
#   scripting  vehicle/scenery script runtime (native OSC + Lua backends)
#   audio      OpenAL sound engine and vehicle sound banks
#   input      keyboard/mouse binding helpers
#   render_math render/math: shared affine matrix operations
#   camera     render/camera: backend-neutral camera matrices and pose helpers
#   motion_data render/motion: backend-neutral camera/object frame history
#   human_geometry render/human: backend-neutral human mesh preparation and skinning
#   render     shared renderer services and map streaming
#   app        window/frame orchestration and the OpenBus executable
#     runtime  frame loop, timing, and application runtime helpers
#     control  game-control HTTP API
#     startup  startup configuration and scheduled bus route discovery
#     traffic  app-side traffic workers, passenger service, and timetable runtime
#     scripting script scheduling and player/AI/map script update orchestration
#     vehicle  player/AI vehicle state, loading, preferences, and interaction
#     weather  custom weather and METAR user interfaces
#     window   GLFW native-window bridge to the Diligent renderer
#     map      map streaming, scenery, tile drawing, and map-light bridges
#     render   Diligent frame renderer and ImGui integration
#     human    human asset preparation and renderer bridge
#     camera   camera data bridge to the Diligent renderer
#     scripting script texture bridge to the Diligent renderer

# Library defaults shared by every first-party module.
set(OPENBUS_METAR_STATION_CSV "${OPENBUS_SOURCE_ROOT}/metar/metar_station_details.csv")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${OPENBUS_METAR_STATION_CSV}")
file(STRINGS "${OPENBUS_METAR_STATION_CSV}" OPENBUS_METAR_STATION_ROWS ENCODING UTF-8)
if(NOT OPENBUS_METAR_STATION_ROWS)
    message(FATAL_ERROR "No METAR station data found in ${OPENBUS_METAR_STATION_CSV}")
endif()
set(OPENBUS_METAR_STATION_CHUNKS "")
set(OPENBUS_METAR_STATION_CHUNK "")
foreach(OPENBUS_METAR_STATION_ROW IN LISTS OPENBUS_METAR_STATION_ROWS)
    if(OPENBUS_METAR_STATION_ROW MATCHES "\\)OPENBUS_METAR\"")
        message(FATAL_ERROR "METAR station data contains the reserved resource delimiter")
    endif()
    string(LENGTH "${OPENBUS_METAR_STATION_CHUNK}" OPENBUS_METAR_CHUNK_LENGTH)
    if(OPENBUS_METAR_CHUNK_LENGTH GREATER 12000)
        string(APPEND OPENBUS_METAR_STATION_CHUNKS
               "R\"OPENBUS_METAR(${OPENBUS_METAR_STATION_CHUNK})OPENBUS_METAR\",\n")
        set(OPENBUS_METAR_STATION_CHUNK "")
    endif()
    string(APPEND OPENBUS_METAR_STATION_CHUNK "${OPENBUS_METAR_STATION_ROW}\n")
endforeach()
string(APPEND OPENBUS_METAR_STATION_CHUNKS
       "R\"OPENBUS_METAR(${OPENBUS_METAR_STATION_CHUNK})OPENBUS_METAR\",\n")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/generated")
file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/generated/MetarStations.h"
    CONTENT "#pragma once\ninline constexpr const char* openbusMetarStationChunks[] = {\n${OPENBUS_METAR_STATION_CHUNKS}};\n")

function(openbus_add_module name)
    cmake_parse_arguments(ARG "" "" "SOURCES;DEPENDS;PRIVATE_DEPENDS" ${ARGN})
    add_library(${name} STATIC ${ARG_SOURCES})
    add_library(OpenBus::${name} ALIAS ${name})
    target_include_directories(${name} PUBLIC "${OPENBUS_SOURCE_ROOT}")
    target_link_libraries(${name} PUBLIC ${ARG_DEPENDS} PRIVATE ${ARG_PRIVATE_DEPENDS})
    openbus_apply_project_settings(${name})
endfunction()

openbus_add_module(openbus_core
    SOURCES
        core/ActiveMetarStations.cpp
        core/AssetWorkerPool.cpp
        core/AtomicFile.cpp
        core/RegularFileReader.cpp
        core/GraphicsPreferences.cpp
        core/UiScale.cpp
        core/Logger.cpp
        core/Metar.cpp
        core/MetarNoaa.cpp
        core/MetarNoaaCache.cpp
        core/MetarNoaaHttp.cpp
        core/PersistentArtifactCache.cpp
        core/WeatherSelection.cpp
        core/MapGeoAnchor.cpp
        core/CabinClimate.cpp
        core/WindshieldWater.cpp
        core/WeatherOptics.cpp
        core/OmsiRoot.cpp
        core/PerfTrace.cpp
        core/SolarLighting.cpp
        core/Variables.cpp
        core/WeatherEnvironment.cpp
        core/WeatherState.cpp
    DEPENDS
        Threads::Threads
)
target_include_directories(openbus_core PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated")
if(WIN32)
    if(MSVC)
        set_property(SOURCE core/WeatherSelection.cpp APPEND PROPERTY COMPILE_OPTIONS /utf-8)
    endif()
    target_link_libraries(openbus_core PRIVATE winhttp)
else()
    find_package(CURL REQUIRED)
    target_link_libraries(openbus_core PRIVATE CURL::libcurl)
endif()
target_compile_definitions(openbus_core PUBLIC
    OPENBUS_ENABLE_PERF_TRACE=${OPENBUS_PERF_TRACE_DEFINE})

openbus_add_module(openbus_control
    SOURCES
        app/control/GameControlApi.cpp
    DEPENDS
        openbus_core
        Threads::Threads
    PRIVATE_DEPENDS
        openbus_http_headers
        openbus_json_headers
)
if(WIN32)
    target_link_libraries(openbus_control PRIVATE ws2_32)
endif()

openbus_add_module(openbus_osc
    SOURCES
        osc/osc.cpp
)

openbus_add_module(openbus_config
    SOURCES
        config/BusConfigLoader.cpp
        config/ConfigurationParser.cpp
        config/HofData.cpp
        config/HumanConfigLoader.cpp
        config/ModelConfigJson.cpp
        config/ModelConfigLoader.cpp
        config/OmsiSkyConfigurationLoader.cpp
        config/SceneryObjectConfigLoader.cpp
        config/TextureSurfaceConfigLoader.cpp
        config/VehicleCatalog.cpp
        config/VehicleConfigLoader.cpp
        config/VehicleGeometry.cpp
        config/WeatherPresetLoader.cpp
    DEPENDS
        openbus_core
    PRIVATE_DEPENDS
        openbus_osc
)

openbus_add_module(openbus_assets
    SOURCES
        assets/O3DLoader.cpp
        assets/ObjLoader.cpp
        assets/PngWriter.cpp
        assets/TextureAssetLoader.cpp
        assets/TextureLoader.cpp
        assets/VehicleTextureResolver.cpp
        assets/VehicleGeometryCache.cpp
        assets/VehicleO3DCodec.cpp
        assets/VehicleMeshGeometry.cpp
        assets/WavLoader.cpp
        assets/XLoader.cpp
    DEPENDS
        openbus_core
        openbus_third_party_headers
    PRIVATE_DEPENDS
        ZLIB::ZLIB
        TIFF::TIFF
)

# Prepared vehicle vertices depend on the exact geometry implementation and
# compilation settings. Reconfigure when those sources change so an old cache
# is not reused after a geometry algorithm edit.
set(OPENBUS_VEHICLE_GEOMETRY_INPUTS
    "${OPENBUS_SOURCE_ROOT}/assets/VehicleMeshGeometry.cpp"
    "${OPENBUS_SOURCE_ROOT}/assets/VehicleMeshGeometry.h"
    "${OPENBUS_SOURCE_ROOT}/assets/VehicleGeometryCache.cpp"
    "${OPENBUS_SOURCE_ROOT}/assets/VehicleGeometryCache.h"
    "${OPENBUS_SOURCE_ROOT}/assets/ObjLoader.h"
    "${OPENBUS_SOURCE_ROOT}/render/ModelVertex.h"
    "${PROJECT_SOURCE_DIR}/CMakeLists.txt"
    "${CMAKE_CURRENT_SOURCE_DIR}/CMakeLists.txt")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${OPENBUS_VEHICLE_GEOMETRY_INPUTS})
set(OPENBUS_VEHICLE_GEOMETRY_ID_INPUT
    "${CMAKE_CXX_COMPILER_ID};${CMAKE_CXX_COMPILER_VERSION};${CMAKE_SYSTEM_NAME};${CMAKE_SYSTEM_PROCESSOR};${CMAKE_CXX_FLAGS};${CMAKE_CXX_FLAGS_DEBUG};${CMAKE_CXX_FLAGS_RELEASE};${CMAKE_CXX_FLAGS_RELWITHDEBINFO};${CMAKE_CXX_FLAGS_MINSIZEREL};${OPENBUS_CXX_STANDARD}")
foreach(OPENBUS_GEOMETRY_INPUT IN LISTS OPENBUS_VEHICLE_GEOMETRY_INPUTS)
    file(SHA256 "${OPENBUS_GEOMETRY_INPUT}" OPENBUS_GEOMETRY_INPUT_HASH)
    string(APPEND OPENBUS_VEHICLE_GEOMETRY_ID_INPUT ";${OPENBUS_GEOMETRY_INPUT_HASH}")
endforeach()
string(SHA256 OPENBUS_VEHICLE_GEOMETRY_ID "${OPENBUS_VEHICLE_GEOMETRY_ID_INPUT}")
target_compile_definitions(openbus_assets PRIVATE
    "OPENBUS_VEHICLE_GEOMETRY_ID=\"${OPENBUS_VEHICLE_GEOMETRY_ID}-$<CONFIG>\"")

openbus_add_module(openbus_physics
    SOURCES
        physics/BusConfiguration.cpp
        physics/BusSimulation.cpp
        physics/RoadWeather.cpp
        physics/RoadFeatures.cpp
        physics/World.cpp
    DEPENDS
        openbus_core
        openbus_config
        openbus_assets
        ${OPENBUS_ODE_TARGET}
)

openbus_add_module(openbus_map
    SOURCES
        map/validation/MapAssetValidation.cpp
        map/validation/chrono/MapAssetValidationChrono.cpp
        map/validation/tiles/MapAssetValidationTiles.cpp
        map/validation/tiles/MapAssetValidationTileSidecars.cpp
        map/validation/models/MapAssetValidationModels.cpp
        map/validation/MapAssetValidationSupport.cpp
        map/validation/scripts/MapAssetValidationScripts.cpp
        map/validation/scenery/MapAssetValidationScenery.cpp
        map/validation/humans/MapAssetValidationHuman.cpp
        map/validation/splines/MapAssetValidationSplines.cpp
        map/validation/vehicles/MapAssetValidationVehicles.cpp
        map/validation/timetable/MapAssetValidationTimetable.cpp
        map/validation/trains/MapAssetValidationTrains.cpp
        map/validation/inventory/MapAssetValidationInventory.cpp
        map/validation/MapAssetValidationCarUse.cpp
        map/validation/MapAssetValidationCompanions.cpp
        map/validation/MapAssetValidationDescriptions.cpp
        map/validation/MapAssetValidationReferences.cpp
        map/validation/MapAssetValidationTextures.cpp
        map/baking/MapBakeArchive.cpp
        map/baking/MapBakeMapIndex.cpp
        map/baking/MapBakeManifest.cpp
        map/collision/MapCollisionBuilder.cpp
        map/collision/poles/MapPoleCollisionBuilder.cpp
        map/collision/scenery/MapSceneryCollisionIndex.cpp
        map/collision/road/MapRoadConnectionIndex.cpp
        map/collision/MapCollisionStreamer.cpp
        map/traffic/config/MapTrafficDensity.cpp
        map/traffic/MapAiTrafficData.cpp
        map/traffic/MapAiTrafficHolidayLoader.cpp
        map/traffic/MapAiTrafficLoader.cpp
        map/MapConfigLoader.cpp
        map/chrono/MapChronoConfigLoader.cpp
        map/tickets/MapTicketCurrencyLoader.cpp
        map/ground/MapGroundTextureConfig.cpp
        map/environment/MapEnvironmentConfig.cpp
        map/MapTileLoader.cpp
        map/geometry/MapRoadGeometry.cpp
        map/geometry/MapRoadRenderGeometry.cpp
        map/geometry/MapSceneryGeometry.cpp
        map/geometry/MapSurfaceGeometry.cpp
        map/geometry/MapSceneryPlacement.cpp
        map/geometry/MapSplineGeometry.cpp
        map/geometry/MapSplineProfile.cpp
        map/traffic/driving/MapTrafficDrivingRuntime.cpp
        map/traffic/driving/MapTrafficObstacleMovement.cpp
        map/traffic/driving/MapTrafficEntryPolicy.cpp
        map/traffic/driving/MapTrafficSpeedPolicy.cpp
        map/traffic/passengers/MapTrafficPassengerRuntime.cpp
        map/traffic/passengers/MapTrafficPassengerJourneys.cpp
        map/traffic/MapRailConsistRuntime.cpp
        map/traffic/MapRailVehicleRuntime.cpp
        map/traffic/MapTrafficRouteRuntime.cpp
        map/traffic/actors/MapTrafficActorRuntime.cpp
        map/traffic/rules/MapTrafficPathRules.cpp
        map/traffic/spawning/MapTrafficRouteSpawnCandidates.cpp
        map/traffic/timetable/MapTrafficRoutePosition.cpp
        map/traffic/network/MapTrafficRouteNetwork.cpp
        map/traffic/network/MapTrafficLaneNetwork.cpp
        map/traffic/spawning/MapTrafficLaneSpawnSelection.cpp
        map/traffic/timetable/MapTrafficLaneTimetable.cpp
        map/traffic/passengers/MapTrafficPassengerPlacement.cpp
        map/traffic/timetable/MapTrafficSchedule.cpp
        map/traffic/geometry/MapTrafficFootprints.cpp
        map/traffic/geometry/MapTrafficRouteSampling.cpp
        map/traffic/timetable/MapTrafficRouteMatching.cpp
        map/traffic/signals/MapTrafficSignals.cpp
        map/geometry/MapWaterGeometry.cpp
        map/materials/SceneryMaterialRuntime.cpp
    DEPENDS
        openbus_config
        openbus_assets
        openbus_physics
)

openbus_add_module(openbus_scenery_preparation
    SOURCES
        render/map/PreparedMapScenery.cpp
    DEPENDS
        openbus_assets
        openbus_config
        openbus_map
)

openbus_add_module(openbus_scripting
    SOURCES
        scripting/ScriptRuntime.cpp
        scripting/ScriptLuaBindings.cpp
        scripting/ScriptNativeBackend.cpp
        scripting/ScriptRuntimeImpl.cpp
        scripting/ScriptTextures.cpp
        scripting/VehicleCabinThermalFallback.cpp
        scripting/VehicleWeatherFallback.cpp
    DEPENDS
        openbus_config
        openbus_assets
    PRIVATE_DEPENDS
        openbus_osc
        OpenBusLua
)

openbus_add_module(openbus_audio
    SOURCES
        audio/SoundEngine.cpp
        audio/VehicleSoundBank.cpp
    DEPENDS
        openbus_assets
        openbus_config
    PRIVATE_DEPENDS
        OpenAL::OpenAL
)

openbus_add_module(openbus_bus_overrides
    SOURCES
        app/vehicle/BusOverrides.cpp
    DEPENDS
        openbus_config
)

openbus_add_module(openbus_input
    SOURCES
        input/MousePickGeometry.cpp
        input/VehicleInputBindings.cpp
        input/VehicleKeyBindings.cpp
    DEPENDS
        openbus_core
        OpenBus::GLFW
)

openbus_add_module(openbus_render_math
    SOURCES
        render/math/MatrixMath.cpp
)

openbus_add_module(openbus_camera
    SOURCES
        render/camera/CameraMath.cpp
    DEPENDS
        openbus_core
        openbus_render_math
)

openbus_add_module(openbus_motion_data
    SOURCES
        render/motion/MotionData.cpp
        render/motion/TemporalUpscaling.cpp
    DEPENDS
        openbus_camera
)

openbus_add_module(openbus_human_geometry
    SOURCES
        render/human/HumanMeshGeometry.cpp
        render/human/HumanSkinning.cpp
    DEPENDS
        openbus_assets
        openbus_config
        openbus_render_math
)

openbus_add_module(openbus_render
    SOURCES
        render/AssetRequestManager.cpp
        render/BusModelLoader.cpp
        render/camera/DirectionalShadowCamera.cpp
        render/LightSelectionSettings.cpp
        render/ReflectionSettings.cpp
        render/camera/SpotlightShadowCamera.cpp
        render/SkyTextureStages.cpp
        render/map/MapRenderer.cpp
        render/map/MapRendererHelpers.cpp
        render/map/MapSceneLoader.cpp
        render/map/MapSceneStreaming.cpp
        render/map/MapSceneIndex.cpp
        render/map/MapSceneTerrain.cpp
        render/map/MapSceneTiles.cpp
        render/map/MapSceneryAssets.cpp
    DEPENDS
        openbus_assets
        openbus_camera
        openbus_config
        openbus_human_geometry
        openbus_map
        openbus_motion_data
        openbus_physics
        openbus_scenery_preparation
        openbus_scripting
)
set(OPENBUS_SMAA_ROOT "${PROJECT_SOURCE_DIR}/third_party/smaa")
set(OPENBUS_SMAA_SHADER "${OPENBUS_SMAA_ROOT}/SMAA.hlsl")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${OPENBUS_SMAA_SHADER}")
file(READ "${OPENBUS_SMAA_SHADER}" OPENBUS_SMAA_SHADER_SOURCE)
string(ASCII 183 OPENBUS_SMAA_MIDDLE_DOT)
string(REPLACE "${OPENBUS_SMAA_MIDDLE_DOT}" "+" OPENBUS_SMAA_SHADER_SOURCE
       "${OPENBUS_SMAA_SHADER_SOURCE}")
string(FIND "${OPENBUS_SMAA_SHADER_SOURCE}" ")OPENBUS_SMAA\"" OPENBUS_SMAA_DELIMITER_POSITION)
if(NOT OPENBUS_SMAA_DELIMITER_POSITION EQUAL -1)
    message(FATAL_ERROR "The SMAA shader contains the reserved C++ resource delimiter")
endif()
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/generated/SmaaShader.h"
    "#pragma once\ninline constexpr char openbusSmaaShader[] = R\"OPENBUS_SMAA(\n${OPENBUS_SMAA_SHADER_SOURCE}\n)OPENBUS_SMAA\";\n")
target_include_directories(openbus_render
    PRIVATE
        "${CMAKE_CURRENT_BINARY_DIR}/generated"
        "${OPENBUS_SMAA_ROOT}/Textures"
)

if(OPENBUS_BUILD_VULKAN_PROBE)
    add_library(openbus_vulkan_backend STATIC
        render/VulkanFunctions.cpp
        render/VulkanRenderer.cpp
    )
    openbus_apply_project_settings(openbus_vulkan_backend)
    target_include_directories(openbus_vulkan_backend
        PUBLIC
            "${CMAKE_CURRENT_SOURCE_DIR}"
        PRIVATE
            "${openbus_vulkan_headers_SOURCE_DIR}/include"
            "${openbus_volk_SOURCE_DIR}"
    )
    target_compile_definitions(openbus_vulkan_backend PRIVATE GLFW_INCLUDE_NONE)
    target_link_libraries(openbus_vulkan_backend
        PUBLIC OpenBus::GLFW
        PRIVATE ${CMAKE_DL_LIBS}
    )
endif()

if(OPENBUS_BUILD_DILIGENT_VULKAN_PROBE OR OPENBUS_BUILD_DILIGENT_RENDERER)
    add_library(openbus_diligent_render STATIC
        render/diligent/DiligentColorPresent.cpp
        render/diligent/DiligentDynamicTexture2D.cpp
        render/diligent/DiligentHumanAsset.cpp
        render/diligent/DiligentHiZOcclusionGpu.cpp
        render/diligent/DiligentMapLighting.cpp
        render/diligent/DiligentSceneLighting.cpp
        render/diligent/DiligentShadowMapArray.cpp
        render/diligent/DiligentMapTileAsset.cpp
        render/diligent/DiligentMapTileSet.cpp
        render/diligent/DiligentMotionRenderTargets.cpp
        render/diligent/DiligentMultisampling.cpp
        render/diligent/DiligentObjModel.cpp
        render/diligent/DiligentPrimitiveRenderer.cpp
        render/diligent/DiligentReflectionTarget.cpp
        render/diligent/DiligentRuntimeTexture2D.cpp
        render/diligent/DiligentSceneFrame.cpp
        render/diligent/DiligentSceneryAsset.cpp
        render/diligent/DiligentSceneryAssetCache.cpp
        render/diligent/DiligentSkybox.cpp
        render/diligent/DiligentSmaa.cpp
        render/diligent/DiligentTexture2D.cpp
        render/diligent/DiligentTexture2DArray.cpp
        render/diligent/DiligentTextureCompression.cpp
        render/diligent/DiligentTexturedMesh.cpp
        render/diligent/DiligentWeatherClouds.cpp
        render/diligent/DiligentWeatherPrecipitation.cpp
        render/diligent/DiligentVehicleAsset.cpp
    )
    target_include_directories(openbus_diligent_render PUBLIC
        "${OPENBUS_SOURCE_ROOT}"
    )
    target_include_directories(openbus_diligent_render SYSTEM PUBLIC
        "${diligentcore_SOURCE_DIR}"
        "${diligentcore_SOURCE_DIR}/Common/interface"
        "${diligentcore_SOURCE_DIR}/Graphics/GraphicsEngine/interface"
        "${diligentcore_SOURCE_DIR}/Platforms/interface"
        "${diligentcore_SOURCE_DIR}/Platforms/Basic/interface"
        "${diligentcore_SOURCE_DIR}/Primitives/interface"
    )
    if(WIN32)
        target_include_directories(openbus_diligent_render SYSTEM PUBLIC
            "${diligentcore_SOURCE_DIR}/Platforms/Win32/interface")
    elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        target_include_directories(openbus_diligent_render SYSTEM PUBLIC
            "${diligentcore_SOURCE_DIR}/Platforms/Linux/interface")
    endif()
    target_include_directories(openbus_diligent_render SYSTEM PRIVATE
        "${diligentcore_SOURCE_DIR}/ThirdParty/Vulkan-Headers/include"
    )
    target_include_directories(openbus_diligent_render PRIVATE
        "${CMAKE_CURRENT_BINARY_DIR}/generated"
        "${OPENBUS_SMAA_ROOT}/Textures"
    )
    target_link_libraries(openbus_diligent_render PUBLIC
        Diligent-Common
        Diligent-GraphicsEngineInterface
        openbus_core
        openbus_assets
        openbus_human_geometry
        openbus_map
        openbus_motion_data
        openbus_scenery_preparation
        ${CMAKE_DL_LIBS}
    )
    openbus_apply_project_settings(openbus_diligent_render)

    add_library(openbus_diligent_ui STATIC
        app/render/DiligentImGuiLayer.cpp
        render/diligent/DiligentImGuiRenderer.cpp
    )
    target_include_directories(openbus_diligent_ui PUBLIC "${OPENBUS_SOURCE_ROOT}")
    target_link_libraries(openbus_diligent_ui PUBLIC openbus_diligent_render openbus_imgui_core)
    target_compile_definitions(openbus_diligent_ui PRIVATE GLFW_INCLUDE_NONE)
    openbus_apply_project_settings(openbus_diligent_ui)

    add_library(openbus_diligent_vulkan STATIC
        render/diligent/DiligentVulkanFrame.cpp
    )
    target_include_directories(openbus_diligent_vulkan PUBLIC
        "${OPENBUS_SOURCE_ROOT}"
        "${diligentcore_SOURCE_DIR}"
    )
    target_link_libraries(openbus_diligent_vulkan PUBLIC
        Diligent-GraphicsEngineVk-static
        openbus_diligent_upscalers
    )
    if(WIN32)
        target_compile_definitions(openbus_diligent_vulkan PUBLIC VK_USE_PLATFORM_WIN32_KHR=1)
    endif()
    openbus_apply_project_settings(openbus_diligent_vulkan)

    add_library(openbus_diligent_upscalers STATIC
        render/diligent/DiligentFsr2Upscaler.cpp
        render/diligent/DiligentDlssUpscaler.cpp
        "${OPENBUS_FSR2_EMBEDDED}"
    )
    target_include_directories(openbus_diligent_upscalers PUBLIC
        "${OPENBUS_SOURCE_ROOT}"
        "${diligentcore_SOURCE_DIR}"
    )
    target_include_directories(openbus_diligent_upscalers SYSTEM PRIVATE
        "${diligentcore_SOURCE_DIR}/ThirdParty/Vulkan-Headers/include"
    )
    target_link_libraries(openbus_diligent_upscalers
        PUBLIC openbus_diligent_render
        PRIVATE
            openbus_core
            openbus_motion_data
            Diligent-GraphicsEngineVk-static
            Diligent-GraphicsTools
            Diligent-GraphicsAccessories
            openbus_fsr2_core
    )
    if(TARGET openbus_nvidia_ngx)
        target_link_libraries(openbus_diligent_upscalers PRIVATE openbus_nvidia_ngx)
    endif()
    openbus_apply_project_settings(openbus_diligent_upscalers)

    add_library(openbus_diligent_app STATIC
        app/window/DiligentWindowBridge.cpp
        app/map/DiligentMapBridge.cpp
        app/map/DiligentMapMousePicking.cpp
        app/human/DiligentHumanBridge.cpp
        app/human/DiligentHumanPreparationBridge.cpp
        app/render/DiligentFrameRenderer.cpp
        app/render/DiligentFrameRendererFrame.cpp
        app/render/DiligentFrameRendererGraphics.cpp
        app/render/DiligentFrameRendererHuman.cpp
        app/render/DiligentFrameRendererLighting.cpp
        app/render/DiligentFrameRendererMap.cpp
        app/render/DiligentFrameRendererVehicle.cpp
        app/render/DiligentFrameRendererWeather.cpp
        app/scripting/DiligentScriptTexture.cpp
        app/vehicle/DiligentVehicleSourceBridge.cpp
        app/vehicle/DiligentVehicleSceneBridge.cpp
        app/vehicle/DiligentVehicleRuntimeTextures.cpp
    )
    target_include_directories(openbus_diligent_app PUBLIC
        "${OPENBUS_SOURCE_ROOT}"
        "${diligentcore_SOURCE_DIR}"
    )
    target_link_libraries(openbus_diligent_app PUBLIC
        openbus_diligent_render
        openbus_diligent_ui
        openbus_diligent_vulkan
        openbus_diligent_upscalers
        openbus_camera
        openbus_input
        openbus_render
        openbus_scripting
        OpenBus::GLFW
    )
    target_compile_definitions(openbus_diligent_app PRIVATE GLFW_INCLUDE_NONE)
    openbus_apply_project_settings(openbus_diligent_app)

endif()

add_executable(OpenBus
    app/CrashHandler.cpp
    app/weather/CustomWeatherUi.cpp
    app/runtime/FrameTiming.cpp
    app/weather/MetarStationUi.cpp
    app/traffic/MapTrafficWorker.cpp
    app/traffic/PassengerServiceRuntime.cpp
    app/traffic/PassengerPresentationRuntime.cpp
    app/traffic/RenderLoopTrafficAnimations.cpp
    app/runtime/RenderLoop.cpp
    app/runtime/RenderLoopCamera.cpp
    app/runtime/RenderLoopCapture.cpp
    app/runtime/RenderLoopDraw.cpp
    app/runtime/RenderLoopInput.cpp
    app/runtime/RenderLoopLifecycle.cpp
    app/runtime/RenderLoopMenuUi.cpp
    app/window/RenderLoopGraphicsSettingsUi.cpp
    app/weather/RenderLoopWeatherUi.cpp
    app/vehicle/RenderLoopBusOverridesUi.cpp
    app/runtime/RenderLoopOnFootUi.cpp
    app/runtime/RenderLoopPlayerTimetableUi.cpp
    app/runtime/RenderLoopScene.cpp
    app/human/DiligentHumanAssetPreparation.cpp
    app/runtime/RenderLoopSimulation.cpp
    app/scripting/RenderLoopScriptUpdate.cpp
    app/runtime/RenderLoopSetup.cpp
    app/runtime/RenderLoopStartupMenu.cpp
    app/traffic/RenderLoopMapTraffic.cpp
    app/SteamPresence.cpp
    app/startup/BusRouteSearch.cpp
    app/startup/EnvironmentOptions.cpp
    app/traffic/PassengerNetwork.cpp
    app/traffic/PassengerStepSoundRuntime.cpp
    app/traffic/PlayerTimetable.cpp
    app/traffic/PlayerTimetableController.cpp
    app/traffic/PlayerTimetableDiagnostics.cpp
    app/traffic/PlayerTripPolicy.cpp
    app/traffic/RenderLoopPlayerTram.cpp
    app/traffic/RenderLoopRailTraffic.cpp
    app/traffic/RenderLoopRailTrafficMotion.cpp
    app/traffic/ScheduledBusTiming.cpp
    app/traffic/RenderLoopTraffic.cpp
    app/traffic/RenderLoopTrafficLoading.cpp
    app/main.cpp
    app/vehicle/Vehicle.cpp
    app/vehicle/VehicleWindshieldRain.cpp
    app/vehicle/VehicleAnimation.cpp
    app/vehicle/VehicleDefinition.cpp
    app/vehicle/VehicleInteraction.cpp
    app/vehicle/VehicleMaterials.cpp
    app/vehicle/VehicleMeshLoading.cpp
    app/vehicle/VehiclePreferences.cpp
    app/vehicle/VehicleVisibility.cpp
)
openbus_apply_project_settings(OpenBus)
target_link_libraries(OpenBus PRIVATE
    openbus_audio
    openbus_bus_overrides
    openbus_control
    openbus_input
    openbus_map
    openbus_physics
    openbus_render
    openbus_scripting
    ${CMAKE_DL_LIBS}
)
if(OPENBUS_BUILD_DILIGENT_RENDERER)
    target_link_libraries(OpenBus PRIVATE openbus_diligent_app)
    target_sources(OpenBus PRIVATE
        app/vehicle/DiligentVehicleBridge.cpp
        app/vehicle/DiligentVehicleScenePreparation.cpp
        app/vehicle/VehicleDiligentTextures.cpp
    )
    target_compile_definitions(OpenBus PRIVATE OPENBUS_DILIGENT_RENDERER_AVAILABLE=1)
endif()
openbus_copy_lua_runtime(OpenBus)
if(OPENBUS_BUILD_DILIGENT_RENDERER AND COMMAND openbus_copy_dlss_runtime)
    openbus_copy_dlss_runtime(OpenBus)
endif()

set(OPENBUS_STEAM_RUNTIME_ROOT "${PROJECT_SOURCE_DIR}/third_party/steamworks/redistributable_bin")
string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" OPENBUS_STEAM_PROCESSOR)
set(OPENBUS_STEAM_RUNTIME "")
if(CMAKE_SIZEOF_VOID_P EQUAL 8)
    if(WIN32 AND OPENBUS_STEAM_PROCESSOR MATCHES "^(x86_64|amd64|x64)$")
        set(OPENBUS_STEAM_RUNTIME "${OPENBUS_STEAM_RUNTIME_ROOT}/win64/steam_api64.dll")
    elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        if(OPENBUS_STEAM_PROCESSOR MATCHES "^(x86_64|amd64|x64)$")
            set(OPENBUS_STEAM_RUNTIME "${OPENBUS_STEAM_RUNTIME_ROOT}/linux64/libsteam_api.so")
        elseif(OPENBUS_STEAM_PROCESSOR MATCHES "^(aarch64|arm64)$")
            set(OPENBUS_STEAM_RUNTIME "${OPENBUS_STEAM_RUNTIME_ROOT}/linuxarm64/libsteam_api.so")
        endif()
    endif()
endif()
if(OPENBUS_STEAM_RUNTIME)
    if(CMAKE_CONFIGURATION_TYPES)
        set(OPENBUS_STEAM_OUTPUT_DIRECTORY "${CMAKE_RUNTIME_OUTPUT_DIRECTORY}/$<CONFIG>")
    else()
        set(OPENBUS_STEAM_OUTPUT_DIRECTORY "${CMAKE_RUNTIME_OUTPUT_DIRECTORY}")
    endif()
    add_custom_target(openbus_steam_runtime
        COMMAND ${CMAKE_COMMAND} -E make_directory "${OPENBUS_STEAM_OUTPUT_DIRECTORY}"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different "${OPENBUS_STEAM_RUNTIME}"
            "${OPENBUS_STEAM_OUTPUT_DIRECTORY}"
        VERBATIM)
    add_dependencies(OpenBus openbus_steam_runtime)
elseif(WIN32 OR CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(WARNING "No Steamworks runtime is available for ${CMAKE_SYSTEM_PROCESSOR} "
        "with ${CMAKE_SIZEOF_VOID_P}-byte pointers; "
        "OpenBus will run without Steam presence")
endif()

if(WIN32)
    target_link_libraries(OpenBus PRIVATE dbghelp windowscodecs winmm)
    add_custom_command(TARGET OpenBus POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy -t "$<TARGET_FILE_DIR:OpenBus>"
            "$<TARGET_FILE:OpenAL::OpenAL>"
        COMMAND_EXPAND_LISTS)
elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_link_options(OpenBus PRIVATE -rdynamic)
endif()

if(MSVC)
    target_link_options(OpenBus PRIVATE
        $<$<CONFIG:Release>:/DEBUG>
        $<$<CONFIG:Release>:/OPT:REF>
        $<$<CONFIG:Release>:/OPT:ICF>
        $<$<CONFIG:RelWithDebInfo>:/OPT:REF>
        $<$<CONFIG:RelWithDebInfo>:/OPT:ICF>)
endif()
