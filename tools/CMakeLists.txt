# Developer tools built alongside the game.

add_executable(OpenBusConfigAudit config_audit.cpp)
target_link_libraries(OpenBusConfigAudit PRIVATE openbus_config openbus_osc)
add_test(NAME OpenBusConfigAudit.texture-surface
    COMMAND OpenBusConfigAudit
        "${PROJECT_SOURCE_DIR}/tests/fixtures/config_audit/texture_surface.bmp.cfg")
set_tests_properties(OpenBusConfigAudit.texture-surface PROPERTIES
    PASS_REGULAR_EXPRESSION "VALID.*texture-surface-cfg")
add_test(NAME OpenBusConfigAudit.texture-surface.invalid
    COMMAND OpenBusConfigAudit
        "${PROJECT_SOURCE_DIR}/tests/fixtures/config_audit/invalid_texture_surface.tga.cfg")
set_tests_properties(OpenBusConfigAudit.texture-surface.invalid PROPERTIES WILL_FAIL TRUE)

add_executable(OpenBusMapAssetCheck map_asset_check.cpp)
target_link_libraries(OpenBusMapAssetCheck PRIVATE openbus_map)

add_executable(OpenBusMapModelPositionCheck
    map_model_position_check.cpp
    MapModelPositioningValidation.cpp
)
target_link_libraries(OpenBusMapModelPositionCheck PRIVATE openbus_map)
target_include_directories(OpenBusMapModelPositionCheck PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")

add_executable(obj_bundle obj_bundle.cpp)
target_link_libraries(obj_bundle PRIVATE openbus_assets)

add_executable(uno3d_converter "${PROJECT_SOURCE_DIR}/uno3d/o3d_to_obj.cpp")
target_link_libraries(uno3d_converter PRIVATE openbus_core openbus_third_party_headers)

add_executable(OpenBusSpotlightSelectionBenchmark SpotlightSelectionBenchmark.cpp)
target_include_directories(OpenBusSpotlightSelectionBenchmark PRIVATE "${OPENBUS_SOURCE_ROOT}")
add_test(NAME OpenBusSpotlightSelectionBenchmark.smoke
    COMMAND OpenBusSpotlightSelectionBenchmark 3000)
add_test(NAME OpenBusSpotlightSelectionBenchmark.invalid
    COMMAND OpenBusSpotlightSelectionBenchmark 0)
set_tests_properties(OpenBusSpotlightSelectionBenchmark.invalid PROPERTIES WILL_FAIL TRUE)
if(OPENBUS_BUILD_DILIGENT_VULKAN_PROBE OR OPENBUS_BUILD_DILIGENT_RENDERER)
    add_executable(OpenBusDiligentFrameRendererProbe
        DiligentFrameRendererProbe.cpp
        DiligentVehicleSourceBridgeProbe.cpp
        "${PROJECT_SOURCE_DIR}/src/render/diligent/DiligentSceneryAssetCache.cpp"
        "${PROJECT_SOURCE_DIR}/src/render/diligent/DiligentTexture2D.cpp"
    )
    target_link_libraries(OpenBusDiligentFrameRendererProbe PRIVATE
        openbus_diligent_app
        OpenBus::GLFW
    )
    target_include_directories(OpenBusDiligentFrameRendererProbe PRIVATE
        "${PROJECT_SOURCE_DIR}/tests"
        "${diligentcore_SOURCE_DIR}/ThirdParty/Vulkan-Headers/include")
    target_compile_definitions(OpenBusDiligentFrameRendererProbe PRIVATE
        NOMINMAX OPENBUS_TEXTURE_ALLOCATION_PROBE_HOOKS
        OPENBUS_SCENERY_ALLOCATION_RETRY_TEST_DELAY_MS=100)
    target_compile_features(OpenBusDiligentFrameRendererProbe PRIVATE cxx_std_23)
    add_test(NAME OpenBusDiligentFrameRendererProbe COMMAND OpenBusDiligentFrameRendererProbe)
    set_tests_properties(OpenBusDiligentFrameRendererProbe PROPERTIES SKIP_RETURN_CODE 77)
endif()

if(OPENBUS_BUILD_DILIGENT_VULKAN_PROBE)
    add_executable(OpenBusDiligentVulkanProbe DiligentVulkanProbe.cpp)
    target_link_libraries(OpenBusDiligentVulkanProbe PRIVATE
        Diligent-Common
        openbus_assets
        openbus_diligent_vulkan
        openbus_map
        openbus_scenery_preparation
        openbus_diligent_render
        openbus_diligent_ui
        openbus_diligent_app
        openbus_scripting
        OpenBus::GLFW
    )
    target_sources(OpenBusDiligentVulkanProbe PRIVATE
        "${PROJECT_SOURCE_DIR}/tests/DiligentColorPresent.cpp"
        "${PROJECT_SOURCE_DIR}/tests/DiligentImGuiRendering.cpp"
        "${PROJECT_SOURCE_DIR}/tests/DiligentPrimitiveRendering.cpp"
        "${PROJECT_SOURCE_DIR}/tests/DiligentTexturedMeshRendering.cpp"
        "${PROJECT_SOURCE_DIR}/src/render/diligent/DiligentTexture2D.cpp"
        "${PROJECT_SOURCE_DIR}/tests/DiligentMotionDataRendering.cpp")
    target_include_directories(OpenBusDiligentVulkanProbe PRIVATE
        "${diligentcore_SOURCE_DIR}"
        "${diligentcore_SOURCE_DIR}/ThirdParty/Vulkan-Headers/include"
        "${PROJECT_SOURCE_DIR}/tests")
    target_compile_definitions(OpenBusDiligentVulkanProbe PRIVATE
        OPENBUS_TEXTURE_ALLOCATION_PROBE_HOOKS OPENBUS_MIP_CANCELLATION_PROBE_HOOKS)
    if(WIN32)
        target_compile_definitions(OpenBusDiligentVulkanProbe PRIVATE VK_USE_PLATFORM_WIN32_KHR=1)
    endif()
    target_compile_features(OpenBusDiligentVulkanProbe PRIVATE cxx_std_23)
    add_test(NAME OpenBusDiligentVulkanProbe COMMAND OpenBusDiligentVulkanProbe
        "${PROJECT_SOURCE_DIR}/uno3d/SitzeU.o3d")
    set_tests_properties(OpenBusDiligentVulkanProbe PROPERTIES
        SKIP_RETURN_CODE 77
        ENVIRONMENT "OPENBUS_REFLECTION_AMBIENT_FLOOR=0.37"
    )
    add_test(NAME OpenBusDiligentVehicleRenderProbe COMMAND OpenBusDiligentVulkanProbe
        --vehicle-rendering-only)
    set_tests_properties(OpenBusDiligentVehicleRenderProbe PROPERTIES
        SKIP_RETURN_CODE 77
        ENVIRONMENT "OPENBUS_REFLECTION_AMBIENT_FLOOR=0.37"
    )
    add_test(NAME OpenBusDiligentMapTileCacheProbe COMMAND OpenBusDiligentVulkanProbe
        --tile-cache-only)
    set_tests_properties(OpenBusDiligentMapTileCacheProbe PROPERTIES SKIP_RETURN_CODE 77)
    # Optional real-map regression checks. Never require proprietary map data in CI.
    set(OPENBUS_TEST_OMSI_ROOT "" CACHE PATH "OMSI installation for installed-map regression tests")
    if(OPENBUS_TEST_OMSI_ROOT)
        set(installedMapsDirectory "${OPENBUS_TEST_OMSI_ROOT}/maps")
        if(NOT IS_DIRECTORY "${installedMapsDirectory}")
            set(installedMapsDirectory "${OPENBUS_TEST_OMSI_ROOT}/Maps")
        endif()
        file(GLOB installedMapConfigs LIST_DIRECTORIES false
            "${installedMapsDirectory}/*/global.cfg")
        foreach(mapConfig IN LISTS installedMapConfigs)
            get_filename_component(mapDirectory "${mapConfig}" DIRECTORY)
            get_filename_component(mapName "${mapDirectory}" NAME)
            add_test(NAME "OpenBusInstalledMap.${mapName}.config"
                COMMAND OpenBusMapConfigProbe "${mapDirectory}")
            add_test(NAME "OpenBusInstalledMap.${mapName}.terrain"
                COMMAND OpenBusDiligentVulkanProbe --map-terrain
                    "${mapDirectory}" "${OPENBUS_TEST_OMSI_ROOT}")
            set_tests_properties("OpenBusInstalledMap.${mapName}.config"
                "OpenBusInstalledMap.${mapName}.terrain"
                PROPERTIES LABELS "installed-maps" TIMEOUT 600 RUN_SERIAL TRUE)
        endforeach()
    endif()
    add_test(NAME OpenBusDiligentVulkanProbe.invalid-arguments
        COMMAND OpenBusDiligentVulkanProbe ignored extra)
    set_tests_properties(OpenBusDiligentVulkanProbe.invalid-arguments PROPERTIES WILL_FAIL TRUE)
endif()

if(TARGET check-probes)
    add_dependencies(check-probes OpenBusConfigAudit OpenBusSpotlightSelectionBenchmark)
    if(TARGET OpenBusDiligentFrameRendererProbe)
        add_dependencies(check-probes OpenBusDiligentFrameRendererProbe)
    endif()
    if(TARGET OpenBusDiligentVulkanProbe)
        add_dependencies(check-probes OpenBusDiligentVulkanProbe)
    endif()
endif()
