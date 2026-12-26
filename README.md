# OpenBus

OpenBus is a C++ bus simulator prototype built on the [Open Dynamics Engine
(ODE)](https://www.ode.org/). It combines fixed-step bus physics with a
Diligent Vulkan production renderer and partial OMSI map rendering. Legacy
OpenGL renderer code and dependencies have been removed. This is a prototype,
not a fully OMSI-compatible simulator.

## Compatibility and validation status

This table summarizes the current implementation, not complete OMSI parity.
Parser probes establish only the parser behavior they exercise; they do not
prove end-to-end rendering or runtime semantics.

For the feature-by-feature native comparison, intentional AI/lighting
divergences, and validation blockers, see the
[OMSI compatibility matrix](Docs/OMSI_COMPATIBILITY_MATRIX.md). It separates
OpenBus regression evidence from actual native-parity evidence.

For repeatable in-game scenario setup, runtime diagnostics, and screenshots, see
the [opt-in game control HTTP API](Docs/GAME_CONTROL_HTTP_API.md).

| Feature | Current status | Implementation | Regression evidence |
| --- | --- | --- | --- |
| Physics and wheel simulation | Fixed-step ODE and per-wheel simulation are active; the deterministic bump/steering/braking stress probe covers two- and three-axle fixtures. Broader tuning remains incomplete. | [`BusSimulation.cpp`](src/physics/BusSimulation.cpp) | [`BusSimulationSteeringProbe.cpp`](tests/BusSimulationSteeringProbe.cpp), [`BusSimulationStabilityProbe.cpp`](tests/BusSimulationStabilityProbe.cpp), [`BusSimulationStressProbe.cpp`](tests/BusSimulationStressProbe.cpp) |
| Vehicle/model loading | Core MAN DL05 and E400 configuration paths are implemented; broad OMSI configuration coverage remains partial. | [`VehicleConfigLoader.cpp`](src/config/VehicleConfigLoader.cpp), [`ModelConfigLoader.cpp`](src/config/ModelConfigLoader.cpp), [`RenderLoop.cpp`](src/app/runtime/RenderLoop.cpp) | [`VehicleConfigProbe.cpp`](tests/VehicleConfigProbe.cpp), [`ModelConfigProbe.cpp`](tests/ModelConfigProbe.cpp); visual procedure: [screenshot plan](Docs/SCREENSHOT_VALIDATION_PLAN.md) |
| Texture decoding and materials | Texture formats and selected material behaviors have focused parser/GPU probes, including alpha mode 2, bump maps, environment-map sampling, transparent sorting, CTC texture replacement, and array-layer bounds. Representative-asset parity and difficult overlap cases remain incomplete. | [`TextureLoader.cpp`](src/assets/TextureLoader.cpp), [`DiligentTexturedMesh.cpp`](src/render/diligent/DiligentTexturedMesh.cpp) | [`TextureLoaderProbe.cpp`](tests/TextureLoaderProbe.cpp), [`TextureAddressModeProbe.cpp`](tests/TextureAddressModeProbe.cpp), [`MaterialRenderingProbe.cpp`](tests/MaterialRenderingProbe.cpp), [`VehicleDrawSortingProbe.cpp`](tests/VehicleDrawSortingProbe.cpp), [`VehicleMaterialSelectionProbe.cpp`](tests/VehicleMaterialSelectionProbe.cpp), [`AssetRequestManagerProbe.cpp`](tests/AssetRequestManagerProbe.cpp); visual gaps: [incomplete visual checks](Docs/SCREENSHOT_VALIDATION_PLAN.md#incomplete-feature-visual-checks) |
| Map, terrain, scenery, and roads | Partial: map-wide traffic, lane, and attachment indexes are still built at startup. Terrain, scenery, water, and road assets load on demand as tiles enter the active window; inactive tile-local render resources are evicted after the replacement window is ready. Startup parses tile text for global indexes and retains up to eight parsed records nearest the spawn for initial-window reuse; other active or revisited tiles are parsed on demand. Collision mesh preparation runs in a CPU worker and ODE publication stays on the simulation thread, limited to one tile per update. The setup menu prepares its initial window asynchronously; direct-spawn startup waits synchronously for its initial window and collision neighborhood. Static text/binary/MSZIP `.x` meshes and distance-selected scenery LODs now have runtime paths; full OMSI attachment/profile semantics and end-to-end visual/contact validation remain incomplete. | [`MapConfigLoader.cpp`](src/map/MapConfigLoader.cpp), [`chrono/MapChronoConfigLoader.cpp`](src/map/chrono/MapChronoConfigLoader.cpp), [`tickets/MapTicketCurrencyLoader.cpp`](src/map/tickets/MapTicketCurrencyLoader.cpp), [`environment/MapEnvironmentConfig.cpp`](src/map/environment/MapEnvironmentConfig.cpp), [`ground/MapGroundTextureConfig.cpp`](src/map/ground/MapGroundTextureConfig.cpp), [`traffic/config/MapTrafficDensity.cpp`](src/map/traffic/config/MapTrafficDensity.cpp), [`MapTileLoader.cpp`](src/map/MapTileLoader.cpp), [`MapSplineGeometry.cpp`](src/map/geometry/MapSplineGeometry.cpp), [`MapRoadGeometry.cpp`](src/map/geometry/MapRoadGeometry.cpp), [`MapCollisionBuilder.cpp`](src/map/collision/MapCollisionBuilder.cpp), [`collision/poles/MapPoleCollisionBuilder.cpp`](src/map/collision/poles/MapPoleCollisionBuilder.cpp), [`collision/road/MapRoadConnectionIndex.cpp`](src/map/collision/road/MapRoadConnectionIndex.cpp), [`collision/scenery/MapSceneryCollisionIndex.cpp`](src/map/collision/scenery/MapSceneryCollisionIndex.cpp), [`MapCollisionStreamer.cpp`](src/map/collision/MapCollisionStreamer.cpp), [`MapRenderer.cpp`](src/render/map/MapRenderer.cpp), [`SceneryObjectConfigLoader.cpp`](src/config/SceneryObjectConfigLoader.cpp) | [`MapConfigLoaderProbe.cpp`](tests/MapConfigLoaderProbe.cpp), [`MapCollisionBuilderProbe.cpp`](tests/MapCollisionBuilderProbe.cpp), [`MapCollisionStreamerProbe.cpp`](tests/MapCollisionStreamerProbe.cpp), [`MapSplineGeometryProbe.cpp`](tests/MapSplineGeometryProbe.cpp), [`MapRoadGeometryProbe.cpp`](tests/MapRoadGeometryProbe.cpp); in-context visual validation remains |
| Scenery and building night lighting | Partial: `NightMapMode` modes 2–4 fade across 30-minute schedule boundaries with deterministic per-placement variation of up to ±60 minutes. School mode is inactive on weekends; a holiday input is available, but no country/region school-calendar provider is connected. Mode 0 follows ambient/weather brightness. In-game visual parity remains unverified. | [`SceneryMaterialRuntime.cpp`](src/map/materials/SceneryMaterialRuntime.cpp), [`DiligentMapBridge.h`](src/app/map/DiligentMapBridge.h) | [`SceneryMaterialRuntimeProbe.cpp`](tests/SceneryMaterialRuntimeProbe.cpp), [`VariablesProbe.cpp`](tests/VariablesProbe.cpp) |
| Scripts and dynamic displays | Vehicle script/text textures and scenery per-placement script/text texture surfaces, `init`/`frame`, and `[visible]` control are active; full OMSI behavior remains partial. | [`ScriptRuntime.cpp`](src/scripting/ScriptRuntime.cpp), [`MapRenderer.cpp`](src/render/map/MapRenderer.cpp) | [`ScriptTextureRuntimeProbe.cpp`](tests/ScriptTextureRuntimeProbe.cpp) |
| Weather | Partial support: weather presets and METAR update shared variables, distance fog with a sun scattering lobe, visibility-derived haze and sun/ambient tint, volumetric or flat procedural clouds (`rendering.weather_quality`), GPU rain/snow streaks, terrain snow, classified spline-road traction and shading with water and snow accumulation, a physical windshield droplet/wiper model, cabin HVAC/humidity/condensation, and nearest-METAR-station preselection from explicit map coordinates. Map weather schedules are not implemented. | [`WeatherPresetLoader.cpp`](src/config/WeatherPresetLoader.cpp), [`DiligentFrameRendererWeather.cpp`](src/app/render/DiligentFrameRendererWeather.cpp), [`RoadWeather.cpp`](src/physics/RoadWeather.cpp) | [`WeatherPresetProbe.cpp`](tests/WeatherPresetProbe.cpp), [`BusSimulationContactProbe.cpp`](tests/BusSimulationContactProbe.cpp), [`MapSceneryTexcoordRenderingProbe.cpp`](tests/MapSceneryTexcoordRenderingProbe.cpp), [`CloudRenderingProbe.cpp`](tests/CloudRenderingProbe.cpp), [`PrecipitationRenderingProbe.cpp`](tests/PrecipitationRenderingProbe.cpp), [`DiligentWeatherRenderingProbe.cpp`](tests/DiligentWeatherRenderingProbe.cpp), [`WindshieldWaterProbe.cpp`](tests/WindshieldWaterProbe.cpp), [`CabinClimateProbe.cpp`](tests/CabinClimateProbe.cpp) |
| Sound | Player sound runtime is active; AI vehicles select `[sound_ai]` when configured and otherwise fall back to `[sound]`. Full OMSI sound and AI event coverage remain incomplete. | [`VehicleSoundBank.cpp`](src/audio/VehicleSoundBank.cpp), [`VehicleConfigLoader.cpp`](src/config/VehicleConfigLoader.cpp) | [`SoundEngineProbe.cpp`](tests/SoundEngineProbe.cpp), [`VehicleConfigProbe.cpp`](tests/VehicleConfigProbe.cpp) |
| AI traffic, pedestrians, and routes | Partial runtime: asynchronous `.ovh` vehicle construction and model/script loading, asynchronous pedestrian `.hum`/model CFG and mesh loading, scheduled map buses, group-scoped path traffic rules (including `no_unsched_traffic`) for unscheduled road vehicles, provisional right-before-left precedence at equal-priority straight crossings, route-end retirement, sidewalk pedestrians, fixed-cycle plus request-aware SCO signal timing, route-based AI turn indicators, and `unsched_trafficdens.txt` group/day curves for group-specific active targets are active. Pedestrian populations use passenger-density schedules on human paths; vehicle `[rule]` restrictions target unscheduled groups and do not apply to scheduled buses or pedestrians. Group quotas change over time with safe off-screen admission/retirement; the maximum reserved pool is fixed at startup, and unfilled reservations are retried as connected road lanes stream in. AI driver models, lane changing/overtaking, and full OMSI parity remain incomplete. | [path rules](src/map/traffic/rules/MapTrafficPathRules.cpp), [driving](src/map/traffic/driving/MapTrafficDrivingRuntime.cpp), [routes](src/map/traffic/MapTrafficRouteRuntime.cpp), [route networks](src/map/traffic/network/MapTrafficRouteNetwork.cpp), [spawn candidates](src/map/traffic/spawning/MapTrafficRouteSpawnCandidates.cpp), [lane spawn selection](src/map/traffic/spawning/MapTrafficLaneSpawnSelection.cpp), [lane timetable lookup](src/map/traffic/timetable/MapTrafficLaneTimetable.cpp), [actor runtime](src/map/traffic/actors/MapTrafficActorRuntime.cpp), [lane networks](src/map/traffic/network/MapTrafficLaneNetwork.cpp), [passengers](src/map/traffic/passengers/MapTrafficPassengerRuntime.cpp), [passenger placement](src/map/traffic/passengers/MapTrafficPassengerPlacement.cpp), [schedule allocation](src/map/traffic/timetable/MapTrafficSchedule.cpp), [map configuration](src/map/MapConfigLoader.cpp), [asset validation](src/map/validation/MapAssetValidation.cpp), [model validation](src/map/validation/models/MapAssetValidationModels.cpp), [scenery validation](src/map/validation/scenery/MapAssetValidationScenery.cpp), [human validation](src/map/validation/humans/MapAssetValidationHuman.cpp), [spline validation](src/map/validation/splines/MapAssetValidationSplines.cpp), [file inventory](src/map/validation/inventory/MapAssetValidationInventory.cpp), [vehicle validation](src/map/validation/vehicles/MapAssetValidationVehicles.cpp), [tile sidecars](src/map/validation/tiles/MapAssetValidationTileSidecars.cpp), [train validation](src/map/validation/trains/MapAssetValidationTrains.cpp), [timetable validation](src/map/validation/timetable/MapAssetValidationTimetable.cpp), [render-loop traffic](src/app/traffic/RenderLoopMapTraffic.cpp), [traffic loading](src/app/traffic/RenderLoopTrafficLoading.cpp) | [MapTrafficRuntimeProbe.cpp](tests/MapTrafficRuntimeProbe.cpp), [MapConfigLoaderProbe.cpp](tests/MapConfigLoaderProbe.cpp), [AssetRequestManagerProbe.cpp](tests/AssetRequestManagerProbe.cpp); see the [completion TODO](TODO.md) |

`[AIPassFactor]` (default 100) scales passenger-density schedules for initial
and live pedestrian targets and startup pool reservation. Native group/state
factors and association/seat-reservation behavior remain unsupported.

The setup-menu path prepares its initial render window asynchronously. Direct
spawn startup retains a synchronous initial-window wait; initial collision
warm-up remains synchronous.

For a consolidated list of configuration keywords with incomplete support,
including bus model CFG keywords selected by `OPENBUS_MODEL_CONFIG`, see the
[configuration keyword gap index](Docs/UNIMPLEMENTED_CONFIGURATION_KEYWORDS.md).

### Map runtime scope

Startup progress is written to the console and `game.log`, including
configuration loading, renderer initialization, and map phases. Each log entry
includes elapsed milliseconds, a severity (`TRACE`, `DEBUG`, `INFO`, `WARNING`,
or `ERROR`), and its module, for example `[123] [WARNING] Game Texture missing`.
By default, `DEBUG` and more severe messages are written. Set
`OPENBUS_LOG_LEVEL=TRACE` to include detailed sound-source and per-tile map
messages, or use `DEBUG`, `INFO`, `WARNING`, or `ERROR` to set another minimum
severity. Set `OPENBUS_LOG_FILE` to change the log file path (the file is
replaced at startup). If the log file cannot be opened or written, the logger
reports the failure on standard error and continues writing entries to the
console. Periodic map progress summaries remain at `DEBUG`; detailed tile
messages include the current file and counts. These logs do not require
performance tracing.

The ImGui interface scales with the display: by default it follows the desktop scaling factor
or grows with the window height on 1440p/4K screens, and **Graphics settings > Interface scale**
(`ui.scale` in [Docs/GRAPHICS_SETTINGS.md](Docs/GRAPHICS_SETTINGS.md), or `OPENBUS_UI_SCALE`)
selects a fixed 75%–300% scale. Text uses an embedded Roboto font rasterized at the scaled size.

Interactive startup opens an ImGui setup screen. It lists maps with a
`global.cfg` under the configured OMSI root and `.bus` vehicles under
`Vehicles`. Choose a vehicle by its `[friendlyname]` manufacturer and type, then
choose its default appearance or a discovered `.cti` livery, a timetable HOF
source, and a configured number/registration. CTI texture replacements apply to
the selected vehicle, and the default paint uses a matching CTI item when one is
available. The **Timetable HOF** setting can automatically choose the
installed HOF that matches the most map timetable routes, including HOFs shipped
with other bus models; a manual override can select any installed HOF or disable
HOF loading. The selected HOF path and name are exposed to vehicle scripts as
`hof_file` and `hof_name`. Some vehicle scripts may assume a particular HOF
format, so use the manual override if an automatically matched HOF does not work
with that bus. The bus picker defaults to **Spawn in bus**; turn it off to leave
the bus parked and keep walking. Choose a map entrypoint for the bus, defaulting
to the startup menu's selected entrypoint. When on foot, enter a nearby parked bus
using the **Enter bus** button; use **Leave Bus** in the pause menu to get out.
The pause menu can also teleport the bus to the selected entrypoint whenever no
timetable trip is active. After a bus is spawned, its **Player timetable**
panel offers **Drive a scheduled trip**. Select a line, tour/course, trip, and first
stop, then **Start selected trip**. Available routes match the selected HOF's
ordered stop sequence (stop identifiers or display names): the map may include
extra stops between HOF-listed stops, or a shorter map trip may be an ordered
subset of the HOF route. Longer routes with different stop spellings or detours
can also match when their endpoints and most ordered stops agree. A two-stop
HOF sequence for a longer trip must match its endpoints rather than just a
shared section. If an HOF route has no stop list, it is available only
when its line and destination/terminus match the map route. Public line numbers
come from the HOF, except that an `XXX` placeholder uses the map's public line
when available. Departure times come from the map timetable; HOF files do not
supply departure times, and the trip picker sorts departures by their scheduled
start times. Date-active Chrono timetables replace deactivated lines
and add or override timetable data for both player and AI services, so available
lines can change with the selected start date.
Player routes come from the map's schedules and known stop definitions,
independently of complete station links, AI road-route construction, AI depot
buses, or an active AI bus population. Missing or ambiguous stop definitions
are reported in the log. The panel warns if stop locations cannot be resolved:
the trip can still be started, but those stops cannot be serviced.
During an active trip, the outer amber ring marks the 50 m stop-visit radius
centered on the matching editor-only bus-stop object; entering it advances the
timetable independently of passenger boarding. If stops are close together,
the bus must leave the previous visit radius before another stop can count.
The editor-only object can locate a timetable stop even when it has no route
pose. The inner ring marks the
passenger-service area, which still requires slowing near the stop but does not
require opening doors. Passenger queues use authored waiting areas when
available and are generated beside the stop otherwise. The trip HUD reports
onboard passenger count and warns when human models are unavailable, in which
case boarding can proceed without visible passenger actors.
**Cancel selection** closes setup, **Cancel trip now** immediately
releases the assigned trip and its AI replacement policy, and **Stop driving after
this trip** ends the assignment at the terminus. Course progression also stays
within the bus's HOF. Choose a map and one of its entrypoints; the date/time
defaults to the host's current local date and time. **Start in bus** enters the
selected vehicle immediately, while **Start on foot** lets the player enter it
later. Use **WASD** to walk relative to your view and **Space** to jump while
grounded. **F4** toggles mouse look and releases the cursor again to use the
on-foot panel. Walking uses gravity and a collision capsule against terrain,
roads, and static scenery; it is not the bus's flying debug camera. Map and
collision streaming follow the walker. The hidden bus's collision outline is not
drawn on foot. Use the in-game **Spawn selected bus** button to enter the chosen
vehicle at the selected entrypoint. Interactive vehicle selection uses each
`.bus` file's own `[model]` entry; `OPENBUS_BUS_CONFIG` and
`OPENBUS_MODEL_CONFIG` remain available for benchmark/custom runs. Benchmark
mode bypasses the interactive menu and continues to honor the
environment-selected map, spawn, and `OPENBUS_MAP_AI_HOUR` values. ImGui manages
the cursor during setup and on foot; after a bus is spawned, the game manages
the steering crosshair and clickable-control cursors. Bus physics stays frozen
while on foot and resumes when the bus is spawned.

Startup parses tile text once to build the global placement/attachment indexes.
It retains up to eight parsed records nearest the selected spawn point for reuse
when constructing the initial window; other active and revisited tiles are
parsed on demand. Render geometry is constructed only for listed tiles in a
two-tile Chebyshev window around the selected spawn point (up to 5×5 tiles). It
uses the first `[groundtex]` entry as the base and applies numeric
per-tile `.map.<index>.dds` alpha masks to subsequent `[groundtex]` layers. Set
`OPENBUS_MAP_GROUNDTEX` to a zero-based `[groundtex]` index to preview that
texture uniformly, bypassing per-tile masks. Detail-layer and seasonal selection
remain unsupported. Terrain, road, and scenery geometry and their window-owned
GPU resources are retained only for that active window. CPU tile preparation
runs asynchronously, and Diligent Vulkan resources are published on the render
thread as work completes; no shared graphics context or synchronous OpenGL
fallback is used. Terrain and roads use distance/frustum rejection, scenery
uses spatial chunks and
per-instance culling, and `[visible]` is checked per model part. Scenery
runtimes are initialized/ticked only while their source tile is active. When a
tile leaves the active window, its placement runtime and mutable script
variables are released; loading that tile again creates a fresh script
lifecycle. Global placement/attachment indexes remain cached for cross-tile
resolution. Scripts are not paused
merely because the camera frustum excludes them. Tile crossings still rebuild
the full active window (rather than only the entering tile), but construction
and upload happen on the worker. The setup menu prepares the initial active
window asynchronously; direct-spawn startup waits synchronously for readiness.
Scenery script runtimes created by a streamed window are
initialized on the main script thread, at most 32 new runtimes per frame. GPU contention and boundary latency have not been measured.

ODE terrain and road/scenery collision is loaded separately around the player:
the load radius is one tile, and collision remains resident until a tile is more
than two tiles away, but only for tiles with successfully uploaded render
geometry in the current window. Terrain and road/scenery collision meshes are
prepared on a background CPU worker; ODE objects are published/removed on the
simulation thread, at most one completed tile per update. Thus collision is
independent of the camera frustum and scenery `[visible]`, and collision
residency also updates if the resident geometry set changes while the player
remains in the same center tile. The initial collision neighborhood is warmed
synchronously before gameplay; runtime collision preparation is asynchronous,
but ODE setup can still cost time on publication. If preparation falls behind
the player, temporary contact gaps are possible. Physics residency follows
loaded map tiles, not camera visibility.

Random map road traffic uses `.ovh` and `.bus` entries from supported
`[aigroup_2]` groups. `Normal`, `NormalCar(s)`, and `Taxi` use normal-car path
rules; `Emergency` and `Ambulance` use ambulance rules; `Trucks` and
`Commercial`/`Commercials` use their corresponding rules. Other groups and
legacy vehicle-list formats are not supported by this runtime. Depot `.bus`
entries continue to provide scheduled AI buses on timetable routes.
`OPENBUS_MAP_AI_COUNT` sets the density-scaled road-vehicle base population
(default `200`, maximum `1000`). Trucks are permitted on road paths by default
unless the map's path rules explicitly prohibit them; configured group and path
density rules still apply. For mirrored road splines, OpenBus flips
unidirectional lane directions along with their lateral positions, including
one-way carriageways. Bidirectional and pedestrian paths keep their authored
directions. This correction is an OpenBus compatibility policy, not verified
native OMSI behavior. Set `OPENBUS_MIRRORED_ROAD_DIRECTIONS=authored` to restore
the previous behavior for maps that intentionally use mirrored directions;
`correct` is the default. Connected type-0 road paths authored by scenery
objects also contribute traffic lanes and spawn positions. These point-backed
paths appear as unlabeled lines in the F2 path overlay, unlike spline routes
labeled `S<ID>` or `H<ID>`. The selected start date/time drives the in-game
traffic clock's `Time` system variable, which advances using elapsed simulation
time. The selected date sets the system variables `Day`, `Month`, and `Year`;
`DayOfYear` is computed from that date. Traffic weekday schedules derive their
starting weekday from this same calendar (Sunday `0` through Saturday `6`), and
the date advances with simulation time across midnight and year boundaries.
Date-selected Chrono tile overlays merge with base tiles at startup. Supported
`[selobject]` and `[selspline]` edits apply to scenery, attachments, and spline
attachments; cross-tile references and native event precedence remain
unverified. Chrono tile and timetable selections are not reapplied when the
simulation date advances. The setup screen defaults to the host's local date
and time. The current traffic clock is previewed as `TIME HH:MM` in the status
HUD. Road and pedestrian populations follow their map density schedules as the
clock advances, with active population targets recalculated once per simulated
minute rather than every rendered frame. A pool sized for each schedule's
maximum is queued at startup; vehicle instances are constructed and their
scripts loaded on asset workers, while model mesh parsing is deferred to
asynchronous requests. For unscheduled traffic, separate group peaks can require
a queued pool larger than any simultaneous target. There is no fixed active
population cap; available pool capacity and safe spawn positions can still limit
the active population. Active vehicle meshes use the per-frame upload budget in
order of distance to the player, so nearby traffic is prioritized over farther
vehicles. `OPENBUS_MAP_TRAFFIC_DENSITY_MULTIPLIER` scales the map's scheduled
density factor for road vehicles, buses, and pedestrians (default `1.0`, maximum
`1000.0`). The target is the base population times the map's density factor
times this multiplier; high values can request very large pools and consume
substantial resources. The `run.bat` testing launcher defaults it to `10.0`, and
`profile.bat` sets it to `100` for denser profiling traffic; `run.bat` respects
a value already set in the environment; set it to `1.0` for normal scheduled
density. Pedestrian `.hum` and model CFG parsing, mesh parsing, and texture
decoding also use workers. Diligent Vulkan uploads and script initialization
remain on the main/render thread. Road vehicles and buses wait in an inactive queue until
their model and scripts are ready. `OPENBUS_ASSET_WORKERS` sets the shared process-wide asset worker-pool size and
takes precedence; when unset, `OPENBUS_OBJ_WORKERS` also sizes that pool while
limiting outstanding mesh requests per vehicle. The pool defaults to at most
four threads and is capped by detected hardware concurrency. General asset
requests and Diligent scenery preparation share this total capacity, with
separate fair queues so either workload can make progress under contention.
These values set capacity, not guaranteed occupancy: workers are active only
while enough independent tasks are queued. GPU resource creation remains on
the renderer thread; initial scenery warm-up uses a 12 ms publication budget,
then returns to the 4 ms active-play budget.
`OPENBUS_OBJ_LOADS_PER_FRAME` separately limits how many parsed model parts are
integrated per frame. Road traffic may be admitted at clear,
off-screen interior positions on connected lanes; scheduled buses remain
restricted to connected endpoints or their authored timetable origins. Candidate
tile ownership is derived from each sampled world position, so interior
positions on splines crossing tile boundaries can be admitted when their actual
tile is active. Isolated splines and terminal dead ends are excluded from
road-traffic spawn candidates. Pool construction first prioritizes routes with
spawn candidates in the current active tile window for the initial target
population, then fills remaining capacity with map-wide routes; every route is
checked for an active-tile candidate before local priority admission. Among
eligible locations, the worker balances proximity to the player against nearby
traffic, and prefers ordinary road interiors over SCO junction paths and
approaches close to signal stop lines. Positions near actual network entry lanes
receive a modest preference. These are preferences, not additional hard
exclusions. Spawn proposals in the same population plan reserve their positions
so subsequent vehicles can choose different locations. Scheduled bus origins are
unchanged. The runtime active-tile guard remains in force. Admission requires a
clear vehicle footprint, an entry outside the main camera frustum, and at least
50 m clearance from the camera (plus the vehicle radius). Density reductions
remove surplus vehicles only off-screen. Vehicles are retired when they reach an
open route end; subsequent spawns still obey the off-screen and clearance
checks. For visual debugging, set `OPENBUS_MAP_AI_SPAWN_VISIBLE=1` to allow road
AI vehicles and scheduled buses to spawn while the camera can see their entry
positions. Active-tile and vehicle-clearance checks still apply; the default
remains off-screen-only. `.ttl` timetable departure times are parsed and linked
to `.ttp` trips. Matched buses wait for their next departure at or after the
configured starting hour before endpoint admission, including midnight rollover.
Admission waits until the endpoint tile is active, the endpoint is outside the
camera views, and its vehicle-sized clearance is available; a due bus remains
queued while any of those conditions is false. When multiple pooled buses serve
a route, its departure list is partitioned so each bus gets a disjoint subset of
departure times. Timetable `.ttr` entries retain repeated scenery-object IDs and
their selected path indexes, so scheduled route validation checks the complete
ordered path rather than matching only shared road sections. Repeated timetable
checkpoints on an ordinary map spline are matched to that spline's single route
segment, while repeated placed-scenery object IDs retain distinct path
selectors. Exact timetable-selected scenery paths can bridge small authored
vertical offsets (up to 2.5 m) when their horizontal endpoints and headings
align; ordinary road-traffic connectivity keeps its stricter limits. Cotterell
startup validation has recognized complete routes for line 12, U28, and one U18
trip; other trips may be explicitly logged as partial timetable-origin prefix
fallbacks when the map graph cannot reproduce their full authored sequence. A
departure that exactly matches the configured start hour is eligible
immediately, including when the hour is represented as a decimal value. A live
Cotterell check confirmed a minute-483 bus departs once its endpoint tile is
active, the entry is clear, and the camera no longer sees it. A one-bus run then
confirmed route progress at 100 m intervals through 700 m and arrival at the
open route end after 785.68 m. Pedestrian model choices come from the map's
`humans.txt`; `drivers.txt` is reserved for AI driver models and is not used as
a pedestrian roster. Pedestrians follow the authored human-path offsets and
heights, render the configured `.hum` model meshes and textures, and wait at
scheduled pedestrian crossing paths while their assigned signal phase is not
green (states 6-8). Pedestrian O3D weights and `[setbone]` bindings drive a
13-bone procedural gait using joint locations from `[links]`. Missing or
ambiguous vertex influences use approximate weights; the gait and native
animation parity remain approximate. Active pedestrian traffic actors also
occupy collision footprints, so road AI stops/yields rather than sweeping
through them. Pedestrians likewise
pause before occupied vehicle footprints and resume when clear; this is
kinematic avoidance, not physical collision response. Vehicles follow the lane
offsets, heights, and effective travel directions shown by the F2 overlay,
including scenery junction paths. Matching lane endpoints join within 0.5 m
horizontally and vertically; opposite-direction lanes are not used as a forced
return route. Road vehicles make reproducible seeded choices among compatible
straight, left, and right movements. Turns tighter than the vehicle's minimum
turning radius are rejected; authored radius data is used when present,
otherwise a conservative class/wheelbase estimate is used. Genuine loops
continue forward without reversing. Conflicting junction paths use
swept-footprint reservations; authored path/group priority takes precedence. AI
vehicle bodies follow the sampled road surface in all three rotations: yaw
tracks the route at the rear axle, pitch follows the authored grade, and roll
follows road cant. Pitch and roll use the vehicle's heading-relative axes so
uphill travel raises the nose regardless of compass direction. Lane positions
include the authored road skew and height offsets. The configured rearmost axle
follows the route and the vehicle body pivots around it; when axle data is
unavailable, the rear axle is estimated at 30% of the configured bounding-box
length behind the model origin. AI collision footprints and their F2
visualizations use the same body pose. At equal priority, straight crossing
approaches provisionally give precedence to the vehicle approaching from the
right. Once either approach has waited 3 seconds, that preference yields to the
normal tie-breakers to avoid persistent multi-approach cycles. Other
equal-priority movements order straight-like paths (under 45°) before
45–100° bends and sharper turns; faster approaches (under 3 m/s, under 8 m/s,
or more, based on cruise speed so braking does not reverse the ranking) go
before slower ones, then earlier junction arrival and wait age break ties.
Yielding vehicles leave an additional 2 m before conflict points. Right turns
yielding to straight-through traffic stop 4 m before the junction entry when
needed, keeping the waiting vehicle clear of the crossing path so through
traffic can pass instead of deadlocking against it. Synthetic regressions verify
that a waiting
lower-priority movement yields to an approaching higher-priority vehicle,
crossing movements remain clear, and both make progress. When a long turning
vehicle's front extends into the junction while its center is still alongside a
straight-going vehicle, it can yield to that vehicle if priority and the sampled
stopping distance permit; physical collision checks still apply. Complete native
OMSI right-of-way behavior remains unverified.

Traffic accelerates at up to 1.6 m/s^2 and normally brakes at up to 3 m/s^2. If
a signal becomes blocking inside a moving vehicle's braking distance (`speed^2 /
(2 * 3 m/s^2)`, measured to the front-clearance stop point), the vehicle commits
to passing that signal rather than stopping instantly. The decision lasts until
it enters the signalized path; following, junction priority, and collision
checks still apply. Vehicles with enough room to stop, and vehicles already
waiting at red, continue to obey the signal. Lookahead reduces speed before
bends only when the current speed would exceed the curve's safe speed, estimated
with a 4.0 m/s^2 lateral-acceleration limit. A speed-dependent following headway
(0.5 s at walking pace rising to 1.5 s at 13 m/s) plus a 2 m standstill buffer
respond to vehicles ahead, including the player bus, so slow and stopped queues
close up to about 2–3 m while faster traffic keeps a longer gap. Oriented
vehicle footprints and small swept movement steps prevent AI from advancing
through occupied space; an emergency stop can exceed comfortable braking when a
blockage appears too close. A vehicle can continue when its next swept step
increases separation from an external obstacle, so a pedestrian close behind
does not hold it in place while it moves away. Likewise, a close vehicle behind
cannot hold a leader that is moving away; physical separation is still checked
throughout the swept movement. Once a vehicle is committed to a junction, the
swept collision margin is reduced while still preventing physical footprint
overlap. All committed vehicle turns use a 0.15 m clearance from external
vehicle footprints instead of the normal 0.5 m, allowing close, collision-free
turns when the configured bounding boxes are conservative. Vehicles in the same
lane, moving or stopped, are followed with a damped gap model instead of being
treated as parked obstacles, so a queue keeps flowing through a junction behind
a moving leader and creeps up behind a stopped one. Before entering a junction,
a vehicle claims it and waits at the entry line while any vehicle inside or
already admitted would cross or merge into its path, so two approaches never
lock each other inside the box. Straight, separated opposing lanes can pass
without treating the whole junction as a single shared corridor; uncertain
geometry retains conservative checks. A vehicle approaching a junction
constraint below 2 km/h settles to a stop within 0.25 m of its stopping point
instead of creeping indefinitely. A vehicle approaching on a lower-priority
spline gives way at its entry line to any higher-priority vehicle whose path
crosses or merges into its junction movement and would arrive within the same
conflict window (plus a 0.75-second safety margin accounting for vehicle
occupancy); traffic that has already cleared before the turn arrives does not
hold it back; higher-priority vehicles do not wait for such a vehicle's unused
claim. Waiting time orders junction admission among vehicles of equal priority.
Approach priority uses the lowest priority across the current spline and
connected route splines within 150 m, so short low-priority connectors still
affect right-of-way. If a collision cycle nevertheless traps two vehicles inside
a junction, the lower-priority vehicle backs out to the approach when its swept
path is clear, then waits for the other vehicle to exit. Crossing movements use
time-aware three-second lookahead reservations; road-sign right-of-way rules
beyond authored spline priority are not yet modeled. Queues, actual endpoint
spawns, junction entry speeds, off-screen population unloads, route-end
recycling, and lane-network statistics are logged. Route planning tries an
alternative branch if a later turn is impossible, rejecting the entry route if
no drivable exit or loop is reachable. Vehicles exit only at unconnected lane
ends; missing or misaligned authored connections can still terminate a route. AI
buses are selected separately from depot bus definitions. When a connected route
matches a timetable's complete `.ttr` spline chain, buses follow that route and
use its parsed departures; complete matches take priority over fallbacks. If no
complete match exists, OpenBus can use an explicitly logged,
itinerary-inaccurate fallback only when it can follow at least two consecutive
timetable entries from the trip's first checkpoint. Such a bus follows only the
matched prefix, stops at that prefix's end, and does not register player
passenger stops as if the full itinerary were available. Fallbacks do not skip
missing checkpoints or invent connections. They start at the timetable origin
and still wait for a clear, off-screen admission position. Set
`OPENBUS_MAP_BUS_COUNT` to control their population (default `20`, maximum
`200`; `0` disables map AI buses and skips their route search while keeping
player timetables available). The bounded bus pool is created at startup
and buses are admitted at scheduled times. Traffic remains lane-constrained and
kinematic: linked SCO signal timing and stop/jump controls are active, but
native stop-line/sign behavior is incomplete. Safe overtaking and lane changes
are not implemented; opposing-lane passing is not inferred. Articulated runtime
is outside the current supported scope, and physical collision response when
the player drives into AI is not implemented.

Road and timetable route networks are indexed from every tile listed in
`global.cfg` at map startup. AI vehicles retain those predefined lane routes
while rendering tiles stream in and out around the player; crossing a tile
boundary does not truncate or rebuild an actor's route.

Ordinary scenery gets a bilinearly sampled terrain height plus its authored
vertical placement value, unless its SCO/model declares `[absheight]`, in which
case the authored vertical coordinate is absolute. Same-tile spline
attachments/repeaters use typed spline-relative placement; cross-tile chains are
not complete. `[attachObj]` children resolve their parent placement IDs across
map tiles and use the indexed `[new_attachment]` point from the parent SCO/model
config, including the authored anchor and child rotations. Missing
parents/anchors and attachment cycles are skipped with diagnostics.
`[varparent]` references are resolved against map placement IDs. Traffic-light
models marked `[trafficlight]` inherit the signal phase schedule from their
referenced parent so their scripts can drive the visible lamps. When a parent
defines multiple signal groups, the numeric placement label selects the matching
group; uncovered time at the end of a group's cycle is phase `12` (off). SCO
`[traffic_light_stop]` and `[traffic_light_jump]` entries use the native
`light, time, if_request[, jump_to]` layout. A stop holds the shared cycle
clock while its request condition is active; a jump moves that clock to
`jump_to`. A true `if_request` activates when no traffic actor requests the
light; false activates when one does. Vehicle, pedestrian, and player
requests use `[approachdist]`; a zero-distance approach requests only at the
line while stopped. A zero `[traffic_lights_group]` cycle falls back to the
longest configured light schedule, and the cycle starts from the selected map
time. State `12` remains dark and is permissive for vehicles. Signal requests
and stop-line placement are still approximations pending native OMSI
validation. Other scenery-script variable inheritance is not evaluated, and
`[varparent]` is not a spatial attachment link. `[spline_terrain_align]`
currently tilts marked scenery so its local up axis follows the sampled terrain
normal, without changing its position. OMSI's exact semantics for this marker
have not been independently verified, so this is a conservative renderer
interpretation; `[spline_terrain_align_2]` remains unsupported. Scenery
`[texttexture]` and `[scripttexture]` materials are bound per placed instance,
with independent live texture state and transparent text blending; visual parity
against installed directional-sign assets still needs validation. Vehicle and
scenery text updates share successfully loaded fonts for the lifetime of the
process. Restart OpenBus after editing a loaded font definition or image;
missing or failed fonts are retried on later refreshes. Cached font images
remain in memory until exit. Supported
scenery meshes include O3D and static text, binary, and MSZIP-compressed `.x`;
configured nonzero LOD parts are selected by distance using the vehicle LOD
threshold mapping. Animated/skinned `.x` content remains unsupported, and
`[tree]` assets use a crossed-texture-plane preview rather than their helper
mesh. `.sli` rendering parses a subset of `[texture]`, `[profile]`, and
`[profilepnt]` records and tessellates straight and signed-radius centerlines,
but complete road/profile, banking, material, and lane-marking behavior is not
established. Road UV V uses a valid parsed v11+ spline chain offset as its
longitudinal origin; visual continuity and OMSI parity still need confirmation
against linked installed splines.

### Map behavior not implemented or partial

The following map behavior is **not implemented** or remains explicitly partial:

- Animated/skinned DirectX `.x` content; static text, binary, and
  MSZIP-compressed `.x` meshes now load. The tree preview is not the original
  mesh. Cross-tile repeater-master resolution, full `[attachObj]` scripting,
  scenery script-driven animation/material changes, scenery mouse events, and
  attached/repeater scenery collision are incomplete. Per-placement scenery
  `init`/`frame`, `[visible]`, `[usetexttexture]`, and `[usescripttexture]`
  surfaces are active.
- Full `.sli` semantics and visual validation of curved sidewalks, road seams,
  and lane markings. Road-profile textures/material alpha, cant/banking, and
  texture phase across linked splines need representative asset tests. Parsed
  v11+ chain offsets now affect road texture V, but do not resolve links or
  prove visual parity.
- Supported `.sli` profile-strip road geometry and SCO/model scenery collision
  are connected to ODE for tiles within one tile of the bus. Scenery prefers
  `[collision_mesh]`, falls back to `[boundingbox]`, then to first-LOD O3D/X model
  geometry; `[nocollision]` is honored unless the SCO also declares `[surface]`.
  Terrain and road/scenery collision are unloaded beyond a two-tile radius, and
  overlapping road/terrain contacts still need tuning.
- Per-tile/detail/seasonal ground-texture rendering, water rendering, tile
  lightmaps, Chrono map variants, and asynchronous map construction are absent.
  Calendar-based tree/scenery and spline textures select their OMSI seasonal
  variants, including `SummerDry`/legacy `Summer` and `WinterSnowfall` when
  road snow is present; seasonal ground layers remain unsupported.
  Per-tile DDS filenames are inventoried, but their payloads and mapping to
  `[groundtex]` ordinals are unresolved. All map geometry stays resident after
  construction; active-window gating does not free GPU memory. `.map.water`
  records are size/finite-value validated and reported, but their spatial height
  ordering is unresolved, so no water geometry is drawn. Unimplemented bracketed
  sections in tile files and `global.cfg` are reported with line numbers during
  map loading. Global identity, description, seasons, and other documented
  metadata are retained; road/passenger density points drive provisional,
  separate AI population targets. `[variable_terrain]` and
  `[variable_terrainlightmap]` markers are recognized and reported, but their
  dynamic terrain/lightmap behavior is not rendered. `[varparent]` and
  spline-terrain alignment data remain partial. `[rule]` and `[kill_rule]` apply
  supported group-specific speed, density, priority, and vehicle-access settings
  to road paths; see the [OMSI map format
  reference](Docs/OMSI2_MAP_FORMAT_REFERENCE.md). The separate
  `unsched_trafficdens.txt` group/day schedule applies its hourly curves to the
  road-traffic population target, startup pool composition, and per-group active
  targets. The maximum reserved pool is fixed at startup, but unfilled
  reservations are retried as connected road lanes stream in. Weekday schedules
  use the selected map calendar and change day at its midnight, rather than 24
  hours after startup.
- Scheduled OMSI AI buses use matched timetable routes and departures; fixed SCO
  traffic-light schedules stop road traffic and pedestrians on linked paths.
  Signalized scenery instances expose the active phase through
  `trafficlightphase` for model scripts/visibility variables. Visible light
  heads linked by `[varparent]` retain their selected controller schedule even
  when the junction controller is `[onlyeditor]`; its geometry remains hidden.
  The GPU traffic-light probe verifies red, green, yellow, and back to red for
  fixed-cycle and controller-driven schedules through the placement loader,
  model script, visibility, and rendered pixels. Conditional SCO signal
  controls use aggregated traffic requests; `signalroutes.cfg` routing,
  model-specific lamp animation, and full in-game OMSI parity remain
  unverified.

The existing centerline probe validates linked endpoints and signed curve
directions, but does not validate cross-section profile placement, sidewalks,
markings, or visual seams. The [map TODOs](TODO.md#grande-porto-map-support)
track the missing runtime paths and visual evidence.

## Source layout

The engine is split into one static library per module (see
`src/CMakeLists.txt`). Headers are included by module-qualified paths, e.g.
`#include "render/map/MapRenderer.h"`.

| Folder | CMake target | Responsibility | Depends on |
| --- | --- | --- | --- |
| `src/core` | `openbus_core` | Logging, perf tracing, script variables, OMSI root discovery, shared value types | (none) |
| `src/osc` | `openbus_osc` | OMSI script (`.osc`) parser, bytecode compiler and Lua converter | (none) |
| `src/config` | `openbus_config` | OMSI configuration parsers (bus, model `.cfg`, scenery objects, vehicles) | core, osc (private) |
| `src/assets` | `openbus_assets` | Mesh (`.o3d`, `.x`, `.obj`) and texture loading, screenshot writing | core |
| `src/physics` | `openbus_physics` | ODE bus simulation and bus configuration | config, assets |
| `src/map` | `openbus_map` | Map loading, road/spline/water geometry, scenery placement, collision streaming | config, assets, physics |
| `src/scripting` | `openbus_scripting` | Script runtime (native bytecode and Lua backends), script textures | config, assets, osc/Lua (private) |
| `src/audio` | `openbus_audio` | OpenAL sound engine and vehicle sound banks | config |
| `src/input` | `openbus_input` | Keyboard/vehicle key bindings | core, GLFW |
| `src/render/math` | `openbus_render_math` | Shared affine matrix operations | (none) |
| `src/render/camera` | `openbus_camera` | Backend-neutral camera matrices and pose helpers | core, render_math |
| `src/render/motion` | `openbus_motion_data` | Camera/object frame history and temporal upscaling | camera |
| `src/render/human` | `openbus_human_geometry` | Backend-neutral human mesh preparation and skinning | assets, config, render_math |
| `src/render` | `openbus_render` | Shared renderer services and CPU map-scene preparation consumed by the Diligent production renderer | assets, config, map, physics, scripting |
| `src/app/control` | `openbus_control` | Game-control HTTP API | core |
| `src/app` | `OpenBus` executable | Entry point, render loop (`RenderLoop*.cpp`), HUD and per-vehicle rendering in `app/vehicle` | all modules |

Large subsystems keep their public header small and place implementation details
in an internal header (`*Internal.h` / `*Impl.h`) shared by focused translation
units:

- `app/runtime/RenderLoop*.cpp`: lifecycle, input/camera, simulation and drawing; script update
  orchestration is under `app/scripting/`, and passenger service runtime is under `app/traffic/`.
- `render/map/MapSceneLoader.*`: CPU map scene construction (terrain, scenery
  assets, tile content); Diligent map submission lives in the app bridge and
  frame renderer.
- `scripting/Script{RuntimeImpl,Textures,NativeBackend,LuaBindings}.cpp`:
  runtime core, script textures, native OSC backend and Lua bindings.

Vendored code lives in `third_party/` (Lua 5.1, sol2) and is built separately
from engine modules.

Temporal upscaler SDKs are fetched at configure time by
[`cmake/OpenBusUpscalers.cmake`](cmake/OpenBusUpscalers.cmake):
AMD FidelityFX FSR 2.2.1 (MIT license) and the NVIDIA DLSS SDK 310.9.16
(SHA-256 pinned; set `OPENBUS_DLSS_URL_BASE` to a `file://` mirror for
offline builds). The DLSS
runtime is redistributed under the NVIDIA DLSS license, and
`NVIDIA_DLSS_LICENSE.txt` is copied next to the executable. See
[Docs/GRAPHICS_SETTINGS.md](Docs/GRAPHICS_SETTINGS.md) for the `[upscaling]`
settings.

Dear ImGui 1.91.9b is fetched at configure time, and its bundled Roboto Medium font
(Apache License 2.0) is embedded into the executable as the interface font.

## Prerequisites

- CMake 3.21 or newer (required for the configure-preset schema)
- A C++23 compiler
- zlib
- libtiff
- ODE
- GLFW for windowing and input (the game creates a no-API Vulkan window)
- OpenAL
- Lua 5.1 on Linux (Windows uses the bundled Lua 5.1 runtime)
- libcurl development files on Linux (Windows uses WinHTTP)

On Windows with vcpkg, install standalone LLVM (for `clang-cl.exe`) and the
Visual Studio C++ build tools (for the MSVC headers, libraries, and linker):

```powershell
vcpkg install ode:x64-windows glfw3:x64-windows openal-soft:x64-windows zlib:x64-windows tiff:x64-windows
```

Set `OPENBUS_VCPKG_ROOT` to the vcpkg installation directory when it is not
`C:\vcpkg`. The Windows helper discovers Visual Studio C++ tools, the Windows
SDK, LLVM on `PATH`, and Ninja where possible; set `OPENBUS_CLANG_BIN`,
`OPENBUS_CLANG_COMPILER`, `OPENBUS_VS_ROOT`, `OPENBUS_MSVC_ROOT`,
`OPENBUS_WINDOWS_KIT`, `OPENBUS_WINDOWS_KIT_VERSION`, or `OPENBUS_NINJA` to
select specific installations.

On Debian or Ubuntu, install the native development packages:

```bash
sudo apt install build-essential cmake libode-dev libglfw3-dev libglu1-mesa-dev libopenal-dev liblua5.1-0-dev libcurl4-openssl-dev zlib1g-dev libtiff-dev libvulkan-dev libx11-dev
```

The Linux build uses the system GLFW 3.4+/ODE packages when available and falls
back to downloading GLFW 3.4 during CMake configuration when GLFW is not found.
The Diligent Vulkan renderer uses GLFW's X11 platform on Linux (including
through XWayland); a Wayland-native GLFW window is not supported yet.

If `glfw3` is not available through `CMAKE_PREFIX_PATH`, the build now falls
back to downloading GLFW 3.4 during CMake configure. This still requires
internet access at configure time.

## Configure and build

The Windows helper uses the `build-ninja` directory, creating it if needed and
reusing it for subsequent incremental builds. It refuses to launch if an
`OpenBus.exe` process is already running; close that process yourself before
using the helper.

```powershell
.\run.bat
```

Native MSVC is rejected because its CMake C++23 mapping is `/std:c++latest`, not
an exact C++23 mode. The Windows `run.bat` helper initializes the MSVC x64
environment and uses standalone Clang-cl with the Visual Studio-bundled Ninja
executable. Its `windows-clang-ninja` preset builds in `build-ninja` using 12
parallel jobs; the original NMake `build-ode` directory remains untouched. The
first Ninja build compiles from scratch, while subsequent builds recompile only
changed sources. For a manual NMake configure from `cmd.exe`, the helper's
environment variables and preset paths can be overridden before invoking it:

```bat
call windows_clang_env.bat
cmake -S . -B build-ode -G "NMake Makefiles" -DCMAKE_CXX_COMPILER="%OPENBUS_CLANG_COMPILER%" -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE="%OPENBUS_VCPKG_ROOT%/scripts/buildsystems/vcpkg.cmake"
cmake --build build-ode --target OpenBus
```

Release and RelWithDebInfo builds enable interprocedural/link-time optimization
for `OpenBus` by default. Disable it when comparing profiler call boundaries or
when using a toolchain that does not support IPO:

```bat
call windows_clang_env.bat
cmake -S . -B build-ode -G "NMake Makefiles" -DCMAKE_CXX_COMPILER="%OPENBUS_CLANG_COMPILER%" -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE="%OPENBUS_VCPKG_ROOT%/scripts/buildsystems/vcpkg.cmake" -DOPENBUS_ENABLE_IPO=OFF
```

On Linux, use a native build directory and the provided shell helpers:

```bash
chmod +x run.sh profile.sh screenshot.sh convert.sh
./run.sh
```

`run.sh` uses `build-linux-clang` and `profile.sh` uses `build-linux-profile-clang` by
default, so running a profile build does not change the regular run build's
configuration. Both helpers use `clang` and `clang++`; install Clang
or set `OPENBUS_CLANG` and `OPENBUS_CLANGXX` to their executable paths. Set
`BUILD_DIR` to choose another build directory and `OPENBUS_BUILD_JOBS` to
control profile build parallelism (default: 8). Set `OPENBUS_BUS_CONFIG` to the
OMSI-relative bus configuration path to select a vehicle.

Graphics preferences are stored beside each executable. When the regular
build has no `OpenBus_graphics.ini`, `run.sh` initializes it from the default
profile build's saved preferences, if available. Existing regular-build
preferences are preserved. Compare runs with matching graphics settings;
an unconfigured build uses full render scale and enables directional shadows,
which can be substantially more expensive than saved profiling settings.

### Steam presence on Windows and Linux

OpenBus uses the Steamworks SDK 1.65 redistributable supplied in
[`third_party/steamworks/redistributable_bin`](third_party/steamworks/redistributable_bin)
to request OMSI 2 (app ID `252530`) presence. The build copies the matching
Windows x64 or Linux x64/arm64 runtime next to the executable; OpenBus loads it
from there rather than searching other installed games. On unsupported
architectures, including 32-bit builds, OpenBus runs without Steam presence.

To disable Steam presence, set `OPENBUS_STEAM_PRESENCE=0`. The previous
`OPENBUS_STEAM_ROOT` and `OPENBUS_STEAM_API_LIBRARY` discovery settings are
no longer used. Loading the bundled native library still executes code in the
OpenBus process; keep the project and build directories protected from
untrusted modifications. OpenBus does not verify its signature or hash at
runtime.

Steam must be running as the same user and the active account must own OMSI 2.
OpenBus sets `SteamAppId`
and `SteamGameId` to `252530` in its own process and restores their previous
values at shutdown; a `steam_appid.txt` in the working directory, if present,
must contain only `252530`. No files in the OMSI installation are modified.

OpenBus checks the app ID returned by Steam after initialization and runs
callbacks during the setup screen and normal frames. Startup loading may block
callbacks temporarily. Failures are logged under `Steam` and do not prevent
OpenBus from running. Successful initialization is not proof that Steam displays
the expected presence: check the Steam client while OpenBus is running.

## Experimental map asset check

Run the map asset check from OpenBus's startup map-selection screen with
**Check assets**. The scan runs on an asset worker so the setup UI remains
responsive; findings can be selected to inspect their source, reference, and
context. Unknown sections retained from `global.cfg`, environment config files,
base tiles, Chrono tile overlays, and `Chrono.cfg` are labeled `UNSUPPORTED`
rather than reported as missing assets. This is a partial checker, not a
complete Blue Sky replacement.

The command-line checker is also available. Build the `OpenBusMapAssetCheck`
target, then provide the map directory and OMSI installation root, for example
on Windows:

```powershell
.\build-ninja\OpenBusMapAssetCheck.exe "C:\OMSI 2\maps\MyMap" "C:\OMSI 2"
```

It reports the source and missing reference for listed base tiles, terrain and
water sidecars,
objects and spline placements, spline textures, ground textures, and configured
environment sky and cloud textures, plus AI vehicle,
pedestrian, and driver entries understood by the current parsers. It also checks
referenced object, vehicle and human model configurations and supported meshes,
OBJ material libraries, scenery and human CFG and mesh-embedded textures,
configured vehicle resource files, scripts, and referenced variable, string-variable
and constant files. It checks vehicle sound configuration `[sound]` and
`[loopsound]` references for missing files and decodes referenced audio with the
same WAV loader used at runtime. Passenger `[stepsoundpack]` references are
checked under `Sounds\Passengers` and decoded with that loader as well.
Ambiguous blank filenames are reported as uncertain rather than as missing files.
For base-tile car-park markers it checks their selected park-list files and all
listed scenery objects and their dependencies, regardless of occupancy. Invalid,
missing, empty and unreadable lists are reported.
The checker also examines each matching tile in a directory with a `Chrono.cfg`
as an independent overlay on its base tile, using the runtime's overlay parser.
It checks added and replaced objects and splines, changed car-park selections,
and existing terrain and water sidecars. It checks authored scenarios even when
their dates are inactive or invalid, so findings do not establish that a
scenario is active. It also checks the final tile produced by each distinct
date-selected combination of valid scenarios, including selectors targeting
placements introduced by another overlay. It samples scenario start dates and
the days after inclusive end dates, using the runtime's parser and ordering.
Repeated combination diagnostics retain one example date.
If scenario discovery or configuration loading fails, it reports that combined
checks were skipped. These checks reflect OpenBus's current Chrono interpretation,
not verified OMSI parity. When a matching Chrono tile scenario has its own
selected `parklist_p*.txt`, the checker validates that list and its scenery
dependencies instead of silently substituting the base-map list; for combined
overlays it checks matching scenario lists before falling back to the base list.
For configured scenarios without a matching tile overlay, it also checks any
scenario-specific lists whose indices are used by base-map car-park markers;
an absent scenario-specific list is not treated as missing by this supplemental
check. The independent and combined overlay counts are separate from the base-tile count.
It also runs the runtime timetable merge at each valid scenario date transition
and reports parser diagnostics from date-selected timetable files, such as a
departure referencing a missing trip. Station-based passenger trips are retained
when optional route display metadata is absent; a referenced `.ttp` that exists
but has no supported route data is distinguished from a missing trip file;
files without `[station]` or `[station_typ2]` records are identified as such.
The date count is separate from tile counts; this does not establish parity
with all OMSI timetable formats. Fully authored `[station]` routes with aligned
station IDs and nonempty `.ttr` track data do not require `Busstops.cfg` or
`StnLinks.cfg` matching. Stop-link resolution is also skipped for timetables
without scheduled departures; scheduled trips with unresolved stop IDs still
report diagnostics. Unhandled section headers in parsed `.ttp`, `.ttr`, `.ttl`,
`Busstops.cfg`, and `StnLinks.cfg` files are
reported as unsupported and keep the scan incomplete.
An empty display line name does not prevent loading a route when its trip name
and destination are present. A missing destination is also allowed for an
authored station route with a valid matching `.ttr`; the trip key is used as its
display destination.
For supported authored `.ttr` routes, including date-selected Chrono timetable
routes, each track-entry ID is checked against IDs found on parsed spline and
object placements in base tiles and independent Chrono variants. This is a
map-wide ID-presence check; it does not verify the track type, the route's
specific tile, or presence on every scenario date.
Unresolved track-entry findings include the source `.ttr` line number.
For ID-only routes, repeated directed station links are considered equivalent
only when their complete track-entry paths match; divergent paths remain
ambiguous.
BOM-less text is kept unchanged when it is valid UTF-8; on Windows, otherwise
the active Windows code page is used to decode legacy text to UTF-8 before
timetable names are matched against Unicode filenames.
Base AI lists and Chrono `ailists_#upd.cfg` files are scanned for `.bus` and
`.ovh` references in supported `[ailist]`, `[aigroup_2]`, and
`[aigroup_depot_typgroup_*]` sections. `.zug` consists referenced by base
`[ailist]`/`[aigroup_2]` and Chrono `[ailist]`/`[aigroup_2]` sections are also read for
their `.bus` and `.ovh` vehicle entries, which then use the regular vehicle
dependency checks. Consists are resolved from both the OMSI root and its
`Trains` directory, supporting bare filenames and explicit `Trains\` paths.
Unhandled section headers in parsed train consists are reported as unsupported.
Unhandled section headers in a matched HOF file are also reported as unsupported.
For base `[aigroup_2]` groups with an optional HOF name and `[aigroup_depot]`
entries, and Chrono `[aigroup_2]` groups and `[aigroup_depot]` entries, the
declared HOF name is matched against HOFs discoverable for each linked bus type;
unmatched associations are reported against the source list file.
Group and depot association findings use separate categories.
Referenced vehicle path configs accept descriptive labels after the numeric
index in `[pathpnt]` records.
Chrono references are checked across all discovered
scenarios, not date-filtered AI-list content; other traffic update formats and
human/driver changes inside other Chrono update formats remain unchecked.
Scenario-local `humans.txt` and `drivers.txt` lists, when present, are checked
like the base map's lists; non-comment lines that are not `.hum` paths are
reported as unsupported. Explicit `.hum` path lines in `humans_#upd.cfg` and
`drivers_#upd.cfg` are checked, but those update formats remain unsupported.
For vehicle models with resolved meshes, it checks configured primary base
textures, lightmaps, nightmaps, transparency maps, bump maps, active-strength
environment maps, and file-backed free-texture defaults, including material
change items. Used mesh materials are matched to their model-config material
state by index to check the effective base texture, including OBJ, O3D, X, and
OBJ-bundle materials. It uses the vehicle texture lookup rules, skips generated
script/text textures, and reports lookup access errors separately from missing
files. For CTC models, discovered CTI replacement textures are checked for slots
declared by the model's CTC texture configuration. Runtime appearance selection
and other dynamically selected texture variants are not evaluated, so this is
not a guarantee that every possible paint selection resolves.
Vehicle `[couple_back]` references are followed transitively with cycle protection;
this does not imply articulated vehicles are fully implemented in the runtime.
Existing base-tile terrain and water sidecars are also parsed to detect malformed
data using the same readers as the runtime. Configured ticket-pack and currency
files are resolved against the OMSI root and checked for missing files and parser
diagnostics; unhandled ticket-pack and currency sections are explicitly reported
as unsupported. Brace-enclosed currency template examples are ignored, while
malformed data entries still produce diagnostics. Authored coin and bill model
meshes are resolved relative to their currency configuration, parsed, and checked
for embedded material textures. Ticket-pack and currency overrides in every discovered Chrono scenario's
`Chrono.cfg` are checked as well, including inactive scenarios. Other
unrecognized `Chrono.cfg` sections are labeled unsupported. Parser
warnings describe OpenBus's current interpretation and do not necessarily mean
the original OMSI file is invalid. Vehicle model collision meshes, including mesh-bundle entries,
and authored scenery collision meshes are parsed and checked for usable triangles
using their respective runtime rules.
The scan does not convert scripts or write to the OMSI installation.
Otherwise-uninventoried regular files beneath the map root and discovered
Chrono scenario directories are included as unsupported findings. This
conservative inventory does not decode opaque payloads or resolve references
inside them.
The CLI prints a finding count by category after the detailed findings. By
default the checker prints warnings and findings without creating a log file.
Set `OPENBUS_LOG_LEVEL` or `OPENBUS_LOG_FILE` to override those defaults.

Known checker gaps include all runtime-selected repaint or free-texture
variants, references hidden in unsupported sound directives and audio formats
not handled by the runtime WAV decoder, background-image rendering and
unverified `[backgroundimage]` field meanings beyond checking absolute paths
in the second field as image dependencies (relative paths remain unresolved),
some Chrono timetable formats,
`chrono_#upd.cfg` and other unrecognized Chrono update contents, and OMSI
formats outside the parsers listed above. Unsupported sections are reported
when preserved by
OpenBus's global, environment, tile, scenery-object, model, vehicle, human,
spline-profile, timetable, train-consist, HOF, or base/Chrono AI-list parser;
unknown references inside unsupported sections are not resolved. OpenBus's
current runtime map limitations are listed in
[Map behavior not implemented or partial](#map-behavior-not-implemented-or-partial).
A map with no reported
findings is **not**
certified complete or ready to bake. If the manifest cannot be parsed or lists
no tiles, the scan fails instead of producing a complete missing-file list.
The in-game **Check assets** window reports map-input, tile, Chrono, and vehicle
scan progress. This is diagnostic progress only; no bake operation is available
yet. See the
[optional bake workflow and compatibility gates](Docs/MAP_BAKING.md).
The tool returns 1 for findings and 2 for
an incomplete scan without findings, an execution failure, or invalid arguments;
0 is reserved for a future complete scan.

## Experimental map bake archive

A version-1 indexed chunk container, manifest codec, and map-wide tile-index
codec are implemented and covered by probes. The manifest can fingerprint an
explicitly supplied set of source files with SHA-256 and compare dependencies
and settings, but complete
map dependency discovery, map-data serialization, archive building, and runtime
stale-cache handling are not implemented. The archive writer can append chunks
incrementally, stream payloads, and atomically publish a completed container;
it does not yet bake map data or change runtime loading. The original OMSI map
path remains unchanged. The asset validator exposes a partial, deduplicated
source inventory that can be
mapped to rooted logical keys, but it does not certify that the dependency
closure is complete. Scanned vehicle `.cti` appearance and `.hof` depot files
are included in that inventory. The in-game checker reports progress, but bake
progress, cancellation, production building, and runtime cache loading remain
unimplemented. See the
[bake workflow](Docs/MAP_BAKING.md) and
[the archive format specification](Docs/MAP_BAKE_FORMAT.md).

## Running all test probes

Probe executables are excluded from the default build. Run and profile helpers
build only `OpenBus` and its dependencies.

On Windows, run `test.bat`, or select **Tasks: Run Test Task** in VS Code and
choose **Build and run all probes**. The helper configures the
`windows-clang-ninja` preset, builds all test probes, and runs the full CTest
suite with failure output. Build or test failures return a nonzero exit code.
The preset consumes the installation paths prepared by `windows_clang_env.bat`;
use that helper in the same `cmd.exe` session before invoking CMake presets
manually. You can override discovered installations with the environment
variables listed above.

For any configured build directory, the equivalent cross-platform command is:

```sh
cmake --build <build-directory> --target check-probes --parallel 12
```

The target builds probe dependencies before running tests, including probe
variants registered with CTest. GPU probes may be reported as skipped when their
required graphics context is unavailable. The former bgfx lighting preview was
retired during the Diligent migration.

Optional installed-map checks are enabled with the CMake cache setting
`OPENBUS_TEST_OMSI_ROOT` pointing to an OMSI installation and
`OPENBUS_BUILD_DILIGENT_VULKAN_PROBE=ON`. The `installed-maps` CTest label covers
every installed map containing `global.cfg`: configuration, tile and terrain
parsing, sidecar indices, and GPU terrain/texture loading for every terrain tile.
The GPU checks require a working Vulkan display. They do not establish scenery,
traffic, physics, or visual parity with OMSI. Ground-texture sidecar suffix `0`
is supported as the first configured texture, including on single-texture maps;
other numbered layers retain their existing blend order.
When both the legacy terminal suffix and an explicit index name the same layer,
the explicit mask wins. Orphaned masks without a configured ground texture are
logged and skipped at runtime; asset validation continues to report them.
Road-spline references also use case-insensitive lookup so Windows-authored map
paths remain usable on Linux.

For a map-wide scenery collision index diagnostic, build
`OpenBusMapCollisionBuilderProbe` and run it with the map directory and OMSI
root as its two arguments. A zero unresolved count does not prove collision
coverage or safe tile traversal. Add `--issues-by-source` to list counts and a
first example per source tile; omitted geometry can extend beyond that tile.
Counts are issue reports and may include multiple reports for one placement.
Collision publication also reports failed road surface height maps; it retains
the unmodified road mesh when one cannot be applied. It separately reports
terrain-dependent scenery positions that could not be verified, while retaining
the renderer-compatible fallback placement. Publication also reports malformed
collision-relevant spline profile inputs and authored texture offsets; existing
fallback geometry remains in use. These diagnostics do not establish complete
road coverage.

For a small road-collision sample, build `OpenBusMapRoadCollisionSourceIndexProbe`
and run it with the map directory and OMSI root. It builds the first, middle and
last authored tiles, reporting skipped inputs, profile issues, malformed
offsets, tile diagnostics and unsupported profile directives. The prototype
source index treats these unverified inputs, incomplete connection inputs,
ambiguous IDs and unresolved authored joins as unknown, even when they may be
unrelated to collision. Its spline-source build caps generated
road and surface vertices; exceeding the cap fails the build rather than
returning partial collision. This is not a total memory limit, a map-wide
completeness check or a physics traversal test.

## Linting

Install LLVM so `clang-tidy` is available on `PATH`, then run:

```powershell
.\lint.bat -DCMAKE_TOOLCHAIN_FILE=C:/path/to/vcpkg/scripts/buildsystems/vcpkg.cmake
```

This uses the separate `build-lint` directory and enables the project’s
`.clang-tidy` checks without changing the normal `build-ode` configuration.
Additional CMake arguments are passed through and can override the helper's
defaults.

To format the project’s C++ files with `clang-format`, install LLVM and run the
script for your platform:

```powershell
.\format.bat
```

```bash
./format.sh
```

For the usual Linux workflow, format first and then launch the instrumented
build:

```bash
./format.sh && ./profile.sh
```

Run the prototype:

```powershell
.\build-ode\OpenBus.exe
```

The executable opens a Diligent Vulkan-rendered window while the physics runs
at the configured fixed rate.

### OMSI configuration audit

On Windows, run the helper with an OMSI directory (or another directory to
inspect). It builds `OpenBusConfigAudit` in `build-ode` before scanning. The
audit validates map manifests (`global.cfg`), bus configurations and their
referenced models, model configuration files, and OSC scripts:

```powershell
.\audit.bat "C:\Path\To\OMSI 2"
```

Without an argument, the helper uses `OMSI_ROOT` if set, or prompts for a
directory. Set `OPENBUS_BUILD_DIR` to use a different existing CMake build
directory.

The auditor recursively checks `.bus` files, recognized model `.cfg` files, and
`.osc` scripts without writing translated Lua files. Build/output, vendor, and
virtual-environment directories are skipped. Results distinguish `INVALID` from
`UNSUPPORTED`; unknown `.cfg` families are reported as unsupported instead of
being parsed under the wrong grammar. OSC reported as unsupported by OpenBus's
native compiler is not treated as definitely invalid. The process returns 1 if
invalid files were found, 0 otherwise, and 2 for an invalid invocation/root
path.

### Optional binary mesh bundle

To reduce startup parsing and file-open overhead, generate an `.obx` bundle from
converted OBJ meshes. The wrapper configures and builds the bundle tool in
`build-ninja`; its arguments are the model root and optional output path:

```powershell
.\bundle.bat MAN_DL05\Model\DL05_obj
```

`bundle.bat` configures/builds `obj_bundle` in `build-ninja` and passes the
arguments to it. Copy or rename the resulting file to `openbus.obx` beside the
model's converted meshes. OpenBus uses matching bundle entries when available
and falls back to OBJ files for missing entries, so the bundle is optional. The
model CFG still controls mesh order, visibility, animations, and material
overrides.

The Windows build writes a symbolized `game.crash` report with exception
details, registers, module names, and source lines when matching PDB files are
available. It also writes `game.crash.dmp`, which can be opened in Visual Studio
or WinDbg with the matching executable and PDB. The Linux build writes a
`game.crash` stack trace for fatal POSIX signals and unexpected termination.
Build with debug symbols when detailed function names are needed, for example
with `-DCMAKE_BUILD_TYPE=Debug`.

## Current physics model

- ODE world with gravity and a hash-space collision broad phase
- Box chassis with configurable mass and dimensions
- Configurable axle layout, including arbitrary axle count, track width,
  steering, and driven-axle flags
- ODE contact joints for chassis/ground and wheel/ground collisions
- Per-wheel ODE bodies with cylinder geometry, suspension slider joints,
  steering hinges, and wheel rotation hinges
- Per-corner spring-damper suspension, anti-roll forces, tyre friction, braking,
  rolling resistance, aerodynamic drag, steering, bounded chassis attitude
  stabilization, and automatic gearing
- Wheel torque, wheelspin, and skid telemetry derived from the ODE wheel bodies
- Fixed-rate physics (60 Hz by default) with a bounded catch-up budget; if a
  frame exceeds that budget, excess accumulated time is dropped to avoid a
  spiral of death

Interactive vehicle physics is loaded from the `.bus` selected in the startup
menu. Benchmark/custom runs can select a bus with `OPENBUS_BUS_CONFIG`. Relative
paths are resolved against the standard Steam installation at `C:\Program Files
(x86)\Steam\steamapps\common\OMSI 2`; set `OPENBUS_OMSI_ROOT` when OMSI is
installed elsewhere:

```powershell
$env:OPENBUS_OMSI_ROOT = "D:\SteamLibrary\steamapps\common\OMSI 2"
```

Vehicle values are not duplicated in C++. Articulated vehicles are outside the
currently supported scope. The `openbus_articulated` configuration flag is
retained for inspection only; it does not create additional ODE bodies, joints,
collision shapes, or rendered sections, so articulated models must not be
treated as supported vehicles. The parsed configuration is written to
`OpenBus_configuration.json` at startup. Parsed model parts, materials,
visibility variables, animation variables, and wheel bindings are written to
`OpenBus_model_configuration.json` as well. For parts with `[animparent]`,
`parent_animations` shows the variables inherited from the referenced mesh,
which makes door-glass control variables visible.

The model variable store initializes OMSI-style system variables with the local
system date at midday: `Time` is `43200`, `Day`, `Month`, and `Year` come from
the current date, and `DayOfYear` uses OMSI's one-based convention. Defaults include
`NoSound=1`, `Pause=0`, `PrecipType=0` (clear), `PrecipRate=0`,
`Weather_Temperature=20`, `Weather_AbsHum=10`, `Envir_Brightness=1`,
`AutoClutch=0`, and `SunAlt=60`. `Timegap`, `GetTime`, `mouse_x`, and `mouse_y`
are updated from the renderer each frame. Precipitation values are persistent
shared system variables, so configured weather survives frame updates.
`PrecipType` uses OMSI's `0` clear, `1` rain, `2` snow convention.

During a simulation, open the **Pause Menu** with Esc and expand **Weather**
to select an `.owt` preset from `OMSI_ROOT/Weather`, search recently updated
worldwide METAR stations by ICAO code, name or country, or enter a four-character
station identifier directly. **Configure custom weather** opens an
editor initialized from the current weather, with precipitation type and
intensity, temperature (C), absolute humidity (g/m3), relative humidity (%) and
estimated dew point, optional visibility (m),
brightness (0–1), wind direction (degrees from north) and speed (m/s), cloud
base and fog top (m above ground), cloud type, and pressure (hPa). Check **Set**
to enable an optional value; unchecking it leaves that value unspecified.
**Apply custom weather** validates the entries, preserves accumulated surface
conditions and supersedes any pending METAR request; **Cancel** leaves weather
unchanged. Clear custom weather sets precipitation intensity to zero.
**Manage accumulated surface conditions** can dry accumulated road water,
clear road snow, or clear both road and ground snow without changing the weather.
These operations affect global accumulation, not authored snow/slush materials;
precipitation can accumulate again, and remaining snow may melt into road water.
Relative humidity and dew point use the existing liquid-water approximation,
available for temperatures from -40 to 50 C. The dew point is unavailable at
zero humidity, above saturation, or outside the approximation's temperature
range. Pressure is retained but has no simulation effect. Use **Reload presets** after
changing the files. Preset parsing supports UTF-16LE and UTF-8/ASCII files. Rain and snow
are rendered as depth-tested GPU particles in exterior and free-camera views;
the bounded periodic field is an approximation, not an OMSI effect. Wind,
brightness and visibility affect the particles. They are not rendered in
interior or mirror views, and shelter is limited to scene depth occlusion.
The `rendering.weather_quality` graphics setting (`low`, `medium`, `high`; see
[Docs/GRAPHICS_SETTINGS.md](Docs/GRAPHICS_SETTINGS.md)) selects the weather
renderer. Medium and High ray-march a volumetric cloud layer lit by the sun
with Beer-Lambert extinction and forward/back-scattering phase lobes, add
cirrus and visibility-derived horizon haze, and render rain and snow as
streaks whose length follows fall speed, wind, camera motion and exposure
time. A shared optics model (`WeatherOptics`) derives haze color, reddened
direct sunlight and a bluish ambient from visibility and humidity, and scene
fog brightens toward the sun. Low keeps the previous flat cloud plane and
line/disc particles. These are physically motivated approximations, not OMSI
cloud or precipitation assets.
Vehicles without authored scripts use a separate approximate window-weather
fallback: shared precipitation accumulates front, normal and wiped wetness,
while the wiper modes animate and clear only the wiped layer. `W` raises the
wiper mode and `Shift+W` lowers it; configured washer bindings also work. This
fallback is not applied when vehicle scripts are authored, and its precipitation
type, shelter, wind and vehicle-motion behavior is not validated against OMSI.
Independently of the script wetness variables, every vehicle also runs a
physical windshield water model ([`WindshieldWater.cpp`](src/core/WindshieldWater.cpp)):
raindrops strike the glass at a rate set by precipitation and driving speed,
grow and coalesce, stay pinned until gravity and airflow overcome surface
tension, then run off; they also evaporate, take on washer spray and melting
snow, and are swept by the animated wiper arcs, which leave a thin residual
film. The droplet field is shaded on window materials with refraction and
highlights. The rear window shares the windscreen field and the side windows
share one field.

Vehicles also simulate cabin climate ([`CabinClimate.cpp`](src/core/CabinClimate.cpp)):
a lumped air/interior/glass heat and moisture balance with envelope losses,
speed-dependent infiltration, buoyancy-driven exchange through open doors,
open windows, passenger heat and moisture (more in rain from wet clothing), and
an automatic climate unit with heating, dehumidifying cooling, fresh air and
windscreen defrost. Script variables `openbus_hvac_mode` (0 off, nonzero auto),
`openbus_hvac_setpoint` (C), `openbus_hvac_defrost` (0–1) and
`openbus_cabin_window_open` (0–1) control it; outputs include
`openbus_hvac_heat_w`, `openbus_hvac_cool_w`, `openbus_cabin_dewpoint`,
`openbus_windscreen_temp` and `openbus_windscreen_fog`. When the windscreen
falls below the cabin dew point, a condensation film forms and the glass is
rendered misted until defrost or ventilation clears it. When authored scripts
already control cabin temperature, OpenBus keeps their temperature and only
derives humidity and condensation, so heat is never applied twice. Rates are
engineering estimates for a 12 m city bus, not OMSI measurements; solar gain
is not modelled.
The raw preset fog-height, additional precipitation, ground-wetness and snow
fields are retained in the weather snapshot. The first ground-wetness value and
the snow-on-road flag contribute to the approximate wheel grip described below;
the remaining fields are not yet applied. The second
temperature is interpreted as dew point, precipitation intensity is normalized
by 255, cloud height is treated as meters (from 0 to 10,000,000 meters),
and pressure is treated as hPa. Cloud rendering bounds camera-relative height
to that range to keep distant camera positions safe.
OMSI's preset and METAR parsers store the METAR temperature/dew-point pair in
the same fields, and a native precipitation calculation divides the stored
intensity byte by 255. Native METAR parsing also stores Q-prefixed pressure
directly in the preset pressure field, confirming hectopascals; OpenBus retains
pressure but does not yet simulate its effects. The conversion to absolute
humidity, OpenBus's visual precipitation, and the cloud-height reference remain
approximations.

Spline-road triangles with texture `.cfg` surface metadata have approximate
weather-dependent wheel grip. `[puddles]` also enables moisture. Rain and snow
accumulate over simulation time; water dries, and snow melts into water above
freezing. A preset initializes water from its first ground-wetness value and
snow from its snow-on-road flag. Changing fog or applying METAR weather preserves
accumulated road conditions. Wetness reduces grip on moisture-enabled surfaces,
and cold exposure gradually reduces wet-road grip further; warming reverses it.
Accumulated snow and snow/slush
surface types also reduce classified road grip. Dry cold roads and unclassified
surfaces retain their existing grip. These rates and coefficients are
approximations, not OMSI-validated tire physics. Freeze level is a global
cold-exposure proxy, not a physical ice depth. Conditions are not spatial, and
shelter, terrain and scenery-object contacts are not classified yet.
Moisture-enabled spline textures also darken and gain an approximate GPU-lit
specular highlight as water accumulates. This is not a puddle or reflection
simulation; unclassified textures and dry roads retain their normal materials.
Classified spline-road textures also blend toward a snow color as global snow
accumulates, including surfaces without a moisture flag. The GPU applies the
blend before lighting and fog, preserves texture alpha, and reduces the wet
highlight under snow. Terrain base and blended ground-texture layers receive
the same approximate snow shading. Preset `[snow]` and `[snowOnRoad]` seed
terrain and road snow separately; both then accumulate and melt over simulation
time. This is uniform surface tinting, not spatial snow depth, an OMSI-authored
snow texture or accumulation on scenery. Terrain snow currently has no effect
on terrain surface classification; its global coverage reduces wheel grip on
terrain approximately, while dry terrain keeps its previous grip. Wet or icy
terrain without snow is not yet modeled.

Invalid presets report an error and do
not change the current weather. Selecting a station and pressing
**Fetch and apply METAR** requests the report in the background; the current
weather remains active if the request fails. An error is shown in the menu and
logged. After a station is selected, OpenBus refreshes it every ten minutes of
real time, including while paused. Failed refreshes leave the current weather
unchanged and are retried after ten minutes. Applying a preset or custom weather,
stopping automatic updates, or returning to the startup menu cancels the refresh
schedule and prevents an in-flight result from replacing the newer weather. Only
one station request can be in flight at a time; requests are bounded and may delay
shutdown until they finish. The station picker loads NOAA's directory in the
background and shows files modified within the past hour (allowing five minutes
of future clock skew). It refreshes the directory every ten minutes and supports
manual refresh. This is a recent-file indicator, not proof that the report is
fresh or supported. If the directory fails, the picker reports the error and
retains the last activity list, or shows the full catalogue if no list has loaded.
Names and countries come from [`metar_station_details.csv`](src/metar/metar_station_details.csv),
embedded at build time; NOAA stations absent from that file appear by code.
Direct ICAO entry also works for stations not currently listed as active. METAR changes do not
infer cloud style or brightness. Runtime choices replace the startup weather snapshot.
When the map has explicit geographic coordinates, the station dropdown preselects the
nearest listed station and reports its distance. Coordinates come from
`OPENBUS_MAP_LATITUDE` and `OPENBUS_MAP_LONGITUDE`, or from an `openbus_geo.cfg` file in
the map folder containing `latitude = 52.52` and `longitude = 13.40` lines; tile data is
never used to guess a location. Choosing or typing a station manually overrides the
default until **Use nearest station** is pressed. Preselection never fetches weather;
press **Fetch and apply METAR** as usual.

Validated station reports are cached by ICAO after their weather observations
have passed the normal parser, freshness, and supported-weather checks. If NOAA
is unavailable, OpenBus can apply a cached report only while it remains within
the existing two-hour age limit; expired, malformed, or unsupported cache data
is rejected. Cache write failures are logged without blocking a valid online
report. Set `OPENBUS_METAR_CACHE_DIR` to override the cache directory. By
default, reports are stored under `%LOCALAPPDATA%\OpenBus\Cache\METAR` on
Windows, `$XDG_CACHE_HOME/openbus/metar` (or `~/.cache/openbus/metar`) on Linux,
and `~/Library/Caches/OpenBus/METAR` on macOS.

For an offline CSV snapshot, run `python src\metar\validate_metar.py` from the
repository root. It requests the same directory once and writes
`src\metar\metar_data_active.csv`, retaining the metadata columns and including
code-only entries where metadata is missing. Existing output is not overwritten
unless `--force` is provided; `--input` and `--output` select different paths.
The directory timestamps indicate file updates, not observation timestamps.

For startup weather, set `OPENBUS_WEATHER=rain` or `snow`; `clear` (the default)
disables precipitation. `OPENBUS_WEATHER_RATE` accepts `0`–`1` and defaults to
`0.5` for rain/snow. `OPENBUS_WEATHER_TEMPERATURE` sets `Weather_Temperature`
in degrees Celsius (default `20`), and `OPENBUS_WEATHER_ABSHUM` sets
`Weather_AbsHum` in g/m3 (default `10`). Temperature must be above absolute
zero and absolute humidity must be non-negative. `OPENBUS_WEATHER_VISIBILITY`
optionally sets meteorological visibility in meters (finite and non-negative).
It enables approximate GPU distance fog on model and multi-material surfaces,
including reflection views; unknown visibility leaves fog disabled. Visibility
is additionally limited by precipitation intensity, following OMSI's rain and
snow visibility formulas. For non-preset rates, the normalized intensity is
treated as a continuous fraction of the native 0–255 scale. Visibility below
one meter is rendered as one meter. Fog currently uses a blue color
matched to the background and does not model shelter or indoor exposure.
Optionally set `OPENBUS_WEATHER_FOG_HEIGHT` to a non-negative height in meters
above the local ground, or enable and edit the fog layer in the pause menu.
The GPU attenuates only the portion of each view ray inside that layer for
surfaces, clouds and precipitation. The ground reference is sampled at the
player, so the layer does not follow distant terrain. Without a height, fog
extends uniformly; without visibility, fog remains disabled. This physical
layer is an approximation, not a mapping of OMSI preset fog-height values.
Selecting a new preset or METAR replaces the in-game override. Set
`OPENBUS_WEATHER_BRIGHTNESS` to a finite value from `0` to `1` to scale the
automatic daylight brightness. The result scales GPU surface lighting, the
background and fog color, drives ordinary vehicle and uncontrolled scenery nightmaps and
supplies vehicle-local `Envir_Brightness`. Explicitly switched emissive
materials remain lit. Scenery scripts that set `nightlighta` control their
nightmaps instead of weather brightness. Scenery text and free/script textures
also follow daylight brightness unless their materials are emissive.
Vehicle `[spotlight]` definitions selected by `Spot_Select` approximately
illuminate model and road surfaces, including in mirrors. The player's visible
spotlight takes priority, followed by the nearest AI spotlights; reflection
cameras build their own camera-relative selection. Beams do not cast shadows,
and attenuation and cone behavior approximate the native Direct3D spotlight
parameters.
At night, the main view retains a low ambient moonlight contribution that
smoothly increases with daylight; mirror views can apply an additional ambient
floor so scenery outside vehicle headlight beams remains visible.
The bus model defines the beam positions and parameters; vehicle scripts select
which definition is active through `Spot_Select`. Low- and high-beam behavior
therefore depends on the bus's spotlight definitions and script logic rather
than a separate hard-coded high-beam renderer.
Scenery `[maplight]` sources and scenery `[light_enh]`/`[light_enh_2]`
sources now illuminate map and vehicle geometry with radius-based point lighting at night.
The nearest configured number of sources in active scenery tiles are evaluated
per view, including in mirrors; the default is unlimited, and this approximation
has no shadows. Scenery `[light_enh]`/`[light_enh_2]` fixture effects are not
yet rendered.

The simulation clock drives approximate seasonal solar altitude, direction and
daylight. `OPENBUS_SOLAR_LATITUDE` sets latitude in degrees from `-90` to `90`
(default `52.52`). The map clock is interpreted as local solar time, so longitude,
time zones and daylight saving time are not inferred. Map +X is east and +Y is
north. `OPENBUS_SUN_ALTITUDE`, when set to a value from `-90` to `90`, fixes
altitude and daylight while the approximate solar azimuth still follows the
clock. This is not verified OMSI solar behavior.

Set
`OPENBUS_AUTO_CLUTCH` to
`1`, `true`, `yes`, or `on` to publish `AutoClutch=1` (default `0`); this
reports the setting to scripts but does not yet implement automatic clutch
control.

An optional procedural GPU cloud layer is enabled with
`OPENBUS_WEATHER_CLOUD_TYPE=cumulus1`, `cumulus2`, `cumulus3`, or `overcast1`.
The styles are visual approximations, not verified OMSI cloud assets. With no
type selected, the existing clear background is unchanged. Set
`OPENBUS_WEATHER_CLOUD_BASE` to a non-negative height in meters above ground
(default `1500`); the renderer approximates ground elevation using the player
vehicle's current ground height, including in free-camera and mirror views.
`OPENBUS_WEATHER_WIND_DIRECTION` is the direction the wind comes from, in
degrees clockwise from north (`0` inclusive to `360` exclusive), and
`OPENBUS_WEATHER_WIND_SPEED` is a non-negative speed in m/s. When both are
known, the cloud pattern moves with simulation time, assuming map +Y is north;
otherwise it is stationary. Clouds use the current camera, visibility and
daylight brightness in the main view and mirrors. The layer is flat and
procedural, fades near the horizon and does not yet model cloud thickness,
individual layers, sun illumination or flying inside/above clouds.

Alternatively, set `OPENBUS_METAR_STATION` to a four-character
ICAO station identifier, such as `KJFK`, to fetch a NOAA METAR at startup
from `tgftp.nws.noaa.gov` and refresh it every ten minutes. Reports older than two hours or over five minutes in
the future, unavailable reports, incomplete required observations and
unsupported or mixed precipitation cause an error rather than a silent
fallback. Temperature, dew point, visibility, wind speed and sky condition are
required; variable or calm wind has no fixed direction. Dew point is converted
to absolute humidity using a liquid-water approximation limited to -40–50 C.
Visibility bounds are used as approximate distances. Light, moderate and heavy
rain or snow map to rates `0.25`, `0.5` and `0.75`; freezing rain is rendered
as rain and does not yet create ice. The lowest reported cloud base is retained,
but cloud types, fog height and station pressure are not inferred from METAR
altimeter settings. `OPENBUS_WEATHER_BRIGHTNESS`, `OPENBUS_WEATHER_FOG_HEIGHT` and
`OPENBUS_WEATHER_CLOUD_TYPE` may be combined with METAR; the latter is an
explicit visual override, not an inference from METAR cloud cover. In METAR
mode the reported lowest cloud base and wind drive the selected layer; missing
cloud base uses the 1500 m default and missing wind direction leaves it
stationary. These startup overrides are retained across automatic refreshes.
Other `OPENBUS_WEATHER*` settings must be unset in METAR mode.
Supported observation groups follow the
[Aviation Weather Center data guide](https://aviationweather.gov/help/data/);
unsupported groups and forecast/remark sections are retained separately.
Press `P` to pause/resume, or `Esc` to open the pause menu and
pause; rendering and free-camera movement continue while physics, traffic,
passenger service, the simulation clock, script frames, and vehicle key/mouse
script events are paused. The pause menu can stop a scheduled trip immediately
or at its terminus, remove or spawn the player bus when no trip is active, return
to the startup screen, or quit the game. Its Debug Menu can set the map date/time
and skip ahead to the scheduled departure when a player trip is early. Active key
and mouse interactions receive release events as pause begins. On foot, the Spawn
Bus panel searches model/manufacturer, bus type, and configuration filename, then
filters bus types after a model is selected. Configuration filenames distinguish
duplicate type labels. Weather settings populate the shared `PrecipType`,
`PrecipRate`, `Weather_Temperature`, and `Weather_AbsHum` system variables
before scripts run. This does not yet load OMSI map weather schedules or render
independent windshield effects or snow accumulation on scenery.

### Bus overrides

With a player or parked bus available, open **Esc > Bus Overrides** to adjust
that vehicle's lights, reflection/driver cameras, and default/minimum/maximum
field of view. Light transforms and persistent enable/disable state can be
saved, and light copies can be moved or removed. Temporary light toggles last
only for the current session. Overrides are stored in
`%APPDATA%\OpenBus\bus_overrides.json` on Windows (or the user's XDG config
directory on Linux/macOS). Choose whether an override applies to the model,
the selected bus configuration, or the appearance. The most-specific matching
record is applied whole; records do not merge. Unsaved edits can be reverted.

Vehicle-authored scripts can maintain per-vehicle `Cabinair_Temp`,
`Cabinair_AbsHum`, `Cabinair_RelHum` and window-wetness variables using these
weather inputs and `Timegap`; their behavior depends on the bus scripts and
materials. Vehicles without authored scripts get an approximate cabin
temperature initialized from ambient weather and gradually exchanged toward
ambient with a bounded 30-minute time constant; the fallback intentionally
does not simulate heating, ventilation, doors/windows, passengers or humidity.
They also get a separate approximate window-wetness and wiper fallback. Neither
fallback overrides authored scripts. When precipitation type is clear,
vehicle-local `PrecipRate` is zero even if a preset retains a nonzero raw
intensity; already wet windows remain under their respective script or fallback
behavior.

For benchmark/custom runs, `OPENBUS_BUS_CONFIG` accepts an absolute path or a
path relative to `OPENBUS_OMSI_ROOT`. Set the optional `OPENBUS_MODEL_CONFIG` to
select a `.cfg` explicitly; otherwise the loader uses the `.bus` file's
`[model]` entry. These settings do not override interactive vehicle selection.
For example, both paths below are relative to the OMSI installation root:

```powershell
$env:OPENBUS_BUS_CONFIG = "Vehicles/Caetano Levante/Caetano.bus"
$env:OPENBUS_MODEL_CONFIG = "Vehicles/Caetano Levante/Model/model_caetano.cfg"
./build-ode/Release/OpenBus.exe
```

Set `OPENBUS_ODOMETER_MODE` before launching to choose the player odometer:

| Value | Behavior |
| --- | --- |
| `global` (default when unset) | One shared counter across all bus models, starting at zero. |
| `vehicle` | A raw-distance counter per normalized `.bus` configuration path, starting at zero. |
| `vehicle-default` | The same per-model raw distance plus the bus's `[kmcounter_init]` kilometres (zero if absent). |

Fleet numbers and registrations do not affect these counters. The global and
per-model counters are saved separately in `OpenBus_odometer_preferences.txt`;
only the selected counter advances. The two per-model modes share raw mileage,
so changing modes never adds the configured starting mileage twice. Existing
version-2 model distances are retained, with the new global counter starting at
zero. Invalid mode values produce a startup error.

```powershell
$env:OPENBUS_ODOMETER_MODE = "vehicle-default"
```

Every rendered vehicle must provide a `VehiclePlacement` containing its world
`x/y/z` position and yaw in degrees. The renderer can load multiple vehicles in
one process by calling `RenderLoop::AddVehicle` once per `.bus`/`.cfg` pair. The
first vehicle is connected to the shared bus simulation; additional vehicles are
scripted AI models rendered at their declared placements. Set
`OPENBUS_AI_BUS_CONFIG` and `OPENBUS_AI_MODEL_CONFIG` together to add AI
vehicles. `OPENBUS_AI_COUNT` selects the number to spawn (defaults to 1 and is
limited to 200); multiple instances are arranged in a grid. `run.bat` opens the
interactive vehicle selector and defaults the map to Cotterell. The launcher
supplies the MAN DL05 config defaults only when benchmark mode is enabled.

The loader uses `[mass]`, `[boundingbox]`, `[schwerpunkt]`, and `[newachse]`
records, including axle spring, damper, load, and driven flags. The
`bodyHalfLength`, `bodyHalfWidth`, `bodyHalfHeight`, collision dimensions, and
collision offsets are derived from `[boundingbox]`. Because standard OMSI
records do not define wheel thickness or articulation, each file also supplies
`[openbus_wheel_half_width]` and `[openbus_articulated]`. Axle steering is
derived from `Axle_Steering_X_L/R` variables in the referenced model.cfg.

## Renderer controls

Vehicle script bindings use named keyboard keys rather than OMSI numeric key
codes. Pressing an action calls `trigger_<action>`; releasing it calls
`trigger_<action>_off`. At startup, matching vehicle actions inherit their key
and modifier assignments from `Inputs/keyboard.cfg` under `OPENBUS_OMSI_ROOT`;
the documented table below is the fallback when that file is unavailable.

| Key | Vehicle actions |
| --- | --- |
| Num8 | `throttle` |
| Num2 | `brake` |
| Num4 / Num5 / Num6 | `steering_left` / `steering_neutral` / `steering_right` |
| Tab | `clutch` |
| Num+ | `throttle_amplify`, `bus_doorfront5` |
| T | `ticket_give` |
| Shift+T / Ctrl+T | `change_take` / `change_give` |
| `.` | `parking_brake_toggle` |
| Num7 / Num9 / Num. | `blinker_left_set` / `blinker_right_set` / `blinker_off` |
| B | `blinker_warn_toggle` |
| L / Shift+L | `kw_scheinwerfer_toggle` / `kw_standlicht_toggle` |
| F / Ctrl+F | `kw_fernlicht_toggle` / `taster_nebelschluss` |
| M | `kw_m_enginestart` |
| W / Shift+W / Ctrl+W | `kw_wipermode_up` / `cp_wischer_intervall_toggle` / `cp_wischer_wascher_button` |
| H | `horn` |
| Q | `cp_microphone` |
| E | `cp_batterietrennschalter_toggle` |
| 6 / 7 / 8 / 9 | `cp_fahrerlicht_toggle` / `cp_licht_untenrechts_toggle` / `cp_licht_oberdeck_toggle` / `cp_licht_unterdeck_toggle` |
| R / N | `kw_s_R`, `automatic_R` / `kw_s_N`, `automatic_N` |
| 1 / 2 / 3 / 4 / 5 / 6 | `kw_s_1` / `kw_s_2` / `kw_s_3` / `kw_s_4` / `kw_s_5` / `kw_s_6` |
| D | `automatic_D` |
| Num/ / Num* / Num- / Scroll Lock | `bus_doorfront0` / `bus_doorfront1` / `bus_dooraft` / `bus_20h-switch` |
| F5 / F6 / F7 / F8 | `bus_linie_minus` / `bus_ziel_minus` / `bus_ziel_plus` / `bus_linie_plus` |
| F12 | `cp_schalter_kinderwagen` |
| `[` / `/` | `kw_s_plus` / `kw_s_minus` |

Cashdesk, IBIS, and rollband actions are intentionally not assigned yet.
- `0`: outside orbit camera
- `1`-`9`: cameras from the selected `.bus` file in driver/passenger order
- Left/right arrow: step through driver/passenger cameras in file order
- Default camera: the driver camera selected by `[set_camera_std]`
- Hold middle mouse and drag: orbit outside view `0`, or look around the
  selected non-third-person viewport
- Press `F4` to toggle mouse look; while enabled, move the mouse to look around
  without holding a middle button. The cursor is captured until `F4` is pressed
  again, and arrow keys continue to select camera views. Set
  `OPENBUS_MOUSE_LOOK=1` to enable it at startup.
- Hold right mouse and drag vertically: adjust FOV in configured views, or move
  closer/farther in the outside orbit view
- Scroll up/down: zoom in/out
- Press `F3` to toggle the no-clip free camera. Use the up/down arrows to move
  forward/back and left/right to strafe; use `Page Up` / `Page Down` to move
  vertically. Middle-mouse drag looks around, the mouse wheel adjusts movement
  speed, and right-mouse drag adjusts FOV. Freecam does not move the bus or
  change its physics. The active map window and collision streaming remain
  centered on the bus; flying beyond the nearby active tiles will not trigger
  camera-centered map streaming.
- Press `I` to toggle the clickable-geometry overlay: visible clickable meshes
  have yellow bounds and green triangle wireframes (capped at 20,000 triangles).
  `game.log` lists mesh dimensions, mouse events, and mapped script trigger
  availability when the overlay is enabled.
- Press `C` to show the active ODE terrain and road/scenery collision trimeshes
  as an orange wireframe, plus the bus fallback collision box. Static map
  collision streams around the bus (one-tile load radius, two-tile unload
  radius); the debug wireframe refreshes as tiles enter and leave that set.
- Press `F2`, or use **Show traffic route helpers (F2)** in the OpenBus Debug
  Menu, to toggle traffic paths in the active map tiles, including authored
  lane offsets and scenery-object junction paths. SCO `[path]` records are
  tessellated as local spline segments from their position, heading, radius, and
  length fields. Road paths are colored by priority (0 purple, 64 blue, 128
  green, 192 yellow, and 255 red), with a matching F2 legend; human paths are
  magenta. Arrows on paths show their travel direction; bidirectional paths have
  arrows in both directions, and their spline labels show `[BIDIR]`. `H` labels
  identify pedestrian splines; `S` labels identify road splines. Green wireframe
  boxes mark the waiting-passenger slots at registered timetable stops within 75
  m. Their labels show the stop name, ID, and waiting count; an empty queue
  shows its first potential slot. Positions use nearby authored passenger areas
  when available; `[fallback]` identifies generated roadside positions when no
  area is matched. Amber wireframes show editor-only `[busstop]` objects, and
  cyan wireframes show editor-only passenger areas and their authored cabin
  positions. Labels show the map object ID and any stop name. Each passenger
  area is associated with the nearest editor bus stop within 30 m and 2 m
  vertically; this proximity rule is an approximation, not verified native OMSI
  linking. Waiting passengers use its authored positions first; excess
  passengers are distributed inside the authored passenger-area bounds. When no
  area is matched, the generated roadside queue is used. White arrows above
  active AI vehicles show the vehicle's actual facing direction for comparison.
  Orange squares mark unconnected directed starts; red Xs mark unconnected
  directed ends. Connected endpoints have no marker: they have reciprocal links
  or a matching map or scenery path endpoint within 0.5 m horizontally and
  vertically. Matching endpoints are joined in the overlay with a short colored
  connector when a visible gap remains; this does not change AI route
  connectivity. Traffic-light phase, cycle, and control-point
  diagnostics appear in an ImGui panel while F2 is active. The top-left ImGui
  status panel shows the simulation date and time to the second, player
  coordinates, the current map tile and whether it is active, along with
  map/traffic statistics. Signalized road paths show a stopline across the
  authored path width, placed 0.75 m before the controlled path entry (the AI
  stopping boundary). The ImGui traffic-light panel lists junction/object ID
  (`J`), path (`P`), light (`L`), current phase (`PH`), controller clock (`T`),
  cycle and each phase/duration (`C`/`S`), and conditional stop/jump controls
  (`CP`, with `J->` showing the jump target). Signal stoplines are red for stop
  phases, amber for changeover phases, and green for permissive phases.
  Editor-only junction controller records remain included in this diagnostic
  overlay. The status overlay also reports active traffic-light models (`TL`),
  the controller-driven subset (`C`), and counts by current `trafficlightphase`
  value (`PH`); `?:N` marks models whose phase is unavailable.
- Map-driven road vehicles use deterministic starts on authored road routes
  containing at least two linked splines. AI buses are further restricted to
  linked spline chains present in timetable trips with station data. Vehicles
  follow authored link order; closed routes cycle as authored and open routes
  retire at their endpoint rather than reversing back along the path.
- Press `U` to raise the player bus and its physics bodies 5 m at the current
  X/Y location; it then falls naturally under gravity.
- VSync is requested for the startup menu, regardless of `OPENBUS_VSYNC`.
  Gameplay also requests VSync by default; set `OPENBUS_VSYNC=0`, `off`, or
  `false` before launching to disable it for gameplay. The graphics driver or
  display compositor may override the requested swap interval. Set
  `OPENBUS_FPS_CAP=60` to limit rendered gameplay frames to 60 FPS independently
  of VSync; leave it unset for no software frame-rate cap.
- AI traffic, pedestrians, and traffic signals run on a dedicated worker loop.
  Set `OPENBUS_AI_HZ=60` to choose its update rate. If unset, AI follows the
  average rendered FPS over a rolling three-second window, divided by
  `OPENBUS_AI_HZ_DIVISOR` (default `1`); it starts at 60 Hz until an average is
  available. `OPENBUS_MAX_FPS` optionally caps the AI update rate only; it does
  not limit rendering. AI rate is also automatically reduced when the smoothed
  worker tick time exceeds 80% of its configured tick budget. The HUD reports
  the effective AI Hz and average worker tick time in milliseconds.
  `OPENBUS_FPS_CAP` is the separate software render cap and works independently
  of VSync.
- Reflection targets are capped at `1024x1024` by default; mirrors with a lower
  resolution requirement keep their smaller target. Set
  `OPENBUS_REFLECTION_SIZE=256`, `512`, or `1024` to choose the maximum square
  mirror target resolution.
- Mirrors update every rendered frame by default, after rendering their first
  visible frame immediately. Set `OPENBUS_REFLECTION_INTERVAL` to a larger
  value to update less often; values below `1` are treated as `1`.
- Set `OPENBUS_REFLECTION_MAX_FPS=60` to cap mirror refreshes at 60 FPS without
  limiting the main game. The cap is unset by default; when both reflection
  controls are configured, the interval and time-based cap both apply.
- Reflection lighting has a `0.25` minimum ambient level by default, even at
  night. Set `OPENBUS_REFLECTION_AMBIENT_FLOOR=0` to remove that mirror-only
  floor and match the main view's night ambient level, or choose a value from
  `0` to `1` for an intermediate level. This is read once and retained for the
  process lifetime.
- `OPENBUS_MAP_LIGHT_LIMIT` and `OPENBUS_VEHICLE_SPOTLIGHT_LIMIT` independently
  cap the active map point lights and vehicle spotlights per view. Map lights
  have no configured limit by default; their actual capacity is determined by
  the GPU's texture-buffer limit. The map setting accepts a non-negative
  integer, and exceeding the GPU capacity produces an error. Vehicle
  spotlights also have no configured limit by default and use a separate
  texture buffer with its own capacity. Explicit lower limits can
  improve night performance but omit light sources. Use these settings to
  benchmark the performance/lighting-quality trade-off. The default forward
  shader evaluates all selected map lights per fragment, so scenes with many
  active lights can be expensive.
- Set `OPENBUS_MAP_LIGHT_VERTEX_EVALUATION=1` to evaluate scenery point lights
  at mesh vertices and interpolate their contribution across triangles. This
  experimental Gouraud-style path preserves all selected lights and leaves
  vehicle spotlights per-fragment, but can change the appearance on large or
  low-poly surfaces. It is disabled by default; compare fixed-scene captures
  before enabling it for normal play.
- Scenery lights are registered map-wide during loading and use a persistent
  attribute buffer when they fit GPU capacity and are valid. It stores 16 bytes
  of color and radius per source; positions are prepared per view. Changing the
  active tile set does not reupload unchanged source attributes.
  If the full registered set cannot be stored, the renderer uses an active-source
  buffer instead. Each view still prepares and uploads a compact
  view-space position/index list, so moving vehicles and mirrors receive
  current lighting without reuploading the source attributes. Set
  `OPENBUS_STATIC_MAP_LIGHT_BUFFER=0` to use the direct view-space path for
  comparisons or compatibility testing; `1` is the default. If the active
  source set exceeds GPU capacity but the selected lights fit, the renderer
  logs a warning and packs those selected lights into a compact static buffer.
  The persistent source and view buffers each use one texture-buffer texel per
  light; the direct path uses two. Both paths remain subject to GPU capacity.
- Scenery view selection and transforms are reused for repeated draws with the
  same view, active sources, and light limit. A different camera, tile
  selection, source count, or content revision invalidates that cache.
- Scenery lights are registered map-wide, then selected from the active tiles
  and their indexed influence associations. Selected lights retain
  inverse-square tails beyond their configured radius; tails from sources not
  selected by the tile index are not evaluated. The configured scenery-light
  limit may further restrict the selected set.
- Mirror transparency is rendered by default, including in the run/profile
  launchers, which preserve an explicitly supplied value. Set
  `OPENBUS_REFLECTION_TRANSPARENT=0` to render opaque geometry only and reduce
  mirror workload. This also removes alpha-tested and alpha-blended vehicle
  bodywork, not just glass: some AI vehicles will show only their wheels. Leave
  it enabled for complete vehicles in mirrors. The render benchmark explicitly
  disables it for its opaque-only workload. This setting is read once on the
  first mirror draw and retained for the process lifetime.
- Set `OPENBUS_MATERIAL_BATCHING=1` to use the experimental material-table
  shader path. It combines compatible opaque geometry and supports up to 8
  ordinary 2D base textures per group; transparent, animated-material, and
  auxiliary-texture batches remain on the standard path. It is disabled in
  `profile.bat` because the current E400 workload is GPU-bound and the extra
  material texture sampling is slower than the additional draw calls.
- Native OSC bytecode is the default script backend. Scripts that cannot be
  compiled fall back to Lua; set `OPENBUS_SCRIPT_BACKEND=lua` to force Lua for
  debugging.
- OSC numeric values use signed 32-bit floating-point precision in both
  backends. Conditions and logical inputs treat zero as false and any non-zero
  value as true; logical and comparison results are canonical `0` or `1`.
- Scripts normally follow the render rate. Set `OPENBUS_SCRIPT_HZ=30` to run
  vehicle and scenery scripts at 30 Hz while rendering continues at the display
  rate; fixed-rate script ticks receive `Timegap=1/30`. Each update runs at most
  eight catch-up ticks and clamps elapsed time to 250 ms. If more whole ticks
  remain, they are dropped to keep script work bounded; the fractional remainder
  is retained and dropped time is logged periodically. Invalid or non-finite
  rates are logged and scripts follow the render rate.
- Stationary-pointer hover checks refresh every 75 ms (about 13.33 Hz) by
  default. Set `OPENBUS_HOVER_HZ=30` to refresh at 30 Hz, or
  `OPENBUS_HOVER_HZ=0` to check every rendered input frame. Rates are clamped to
  0–1000 Hz; invalid or non-finite values are logged and retain the default.
  Cursor movement, camera changes and clickable-state changes still invalidate
  the cache immediately; clicks are not throttled by this setting.
- Profiling retains at most `1,000,000` events by default. Set
  `OPENBUS_TRACE_MAX_EVENTS=250000` or another positive value to lower the
  memory ceiling. Trace events are flushed incrementally to the JSON file while
  profiling runs, rather than being held until shutdown. The profiling helpers
  default to `10,000,000` events but preserve an explicitly set limit.
- Trace scopes shorter than `1` microsecond are omitted by default. Set
  `OPENBUS_TRACE_MIN_US=5` to omit scopes shorter than five microseconds; values
  below `1` are treated as `1`. The profiling helpers default to `1` microsecond
  and preserve an explicitly set threshold. This filters saved events but does
  not skip scope timer reads, so it reduces trace volume rather than the
  frequency of profiling work.
- Set `OPENBUS_TRACE_SAMPLE_EVERY_N_FRAMES=5` to record every fifth main frame
  and its nested main-thread scopes. This reduces timer and event overhead in
  high-frame-rate captures; the default `1` records every frame. When possible,
  choose a stride coprime with periodic rendering intervals (for example, `5`
  with a four-frame reflection interval); shared factors can cause samples to
  repeatedly hit only some work phases. Scopes on worker threads and
  interval-based profile summaries are not sampled. Because this is a frame
  stride, samples per second still rise with frame rate; increase the stride
  roughly in proportion to FPS to keep a similar sampling rate over time.
  Rendering benchmarks intentionally force CPU trace sampling to every frame
  for comparable frame-time percentiles. Raw trace files include an
  `openbusTraceConfig` object with the main-thread frame stride, minimum scope
  duration, and event cap used for the capture.
- CPU traces include texture-upload scopes for vehicle, map, dynamic script/text,
  and reflection-target uploads. These measure CPU time spent preparing and
  submitting resources, not GPU execution; use a GPU capture tool to measure
  execution on the device.
- Set `OPENBUS_TRACE_TRAFFIC_DETAIL=1` while tracing to split individual traffic
  lookahead samples into curve/speed-limit and clearance scopes. This can
  produce many events and add profiling overhead; leave it unset for normal
  profiling.
- Optional texture downscaling: set `OPENBUS_TEXTURE_SCALE=0.5` before launching
  to upload half-resolution textures; valid range is `0.25`-`1.0`. OpenBus does
  not include a texture-conversion helper; create BC3 DDS files with your
  preferred compatible tool if needed.
- Mesh rendering uses frustum selection and sorted opaque/transparent batches to
  reduce off-screen work and state churn. Set `OPENBUS_FRUSTUM_CULLING=0` to
  disable culling for debugging. Opaque parts are front-to-back and transparent
  parts back-to-front; this is not hardware occlusion-query culling.
- Set `OPENBUS_WHEELS_FROM_ODE=1` to bypass wheel `newanim` transforms and place
  each wheel from its matching ODE body pose. The default is `0`.
- Doppler pitch shifting is disabled by default. Set `OPENBUS_DOPPLER=1` (also
  accepts `true`, `yes`, or `on`) before launch to enable OpenAL Doppler using
  listener and moving-loop velocity estimates. Velocities are reset after long
  frame gaps and capped to avoid pitch spikes on camera/position teleports.
- Production model geometry is uploaded to Diligent Vulkan resources and drawn
  through the Diligent scene renderer.
- Window and door glass remains material-driven in the VBO path; the temporary
  flat glass fallback is no longer used for normal model materials.
- Normal MAN DL05 wheel meshes are removed from the static model pass and
  rendered from the live ODE wheel poses, including suspension, steering, and
  wheel rotation; the wire wheel fallback is used only when an asset is absent.
- The driver camera follows the ODE chassis position, pitch, roll, and heading
- OMSI coordinates use `x=lateral`, `y=longitudinal`, `z=vertical`; OpenBus
  converts them to engine `X=longitudinal`, `Y=lateral`, `Z=vertical` with the
  expected lateral reflection. This applies to CFG positions, camera centers,
  collision offsets, OBJ vertices, normals, and mesh pivots.
- O3D pivot matrices are animation metadata, not additional mesh placement
  transforms. Mirrored meshes are detected from pivot determinant and
  face/normal agreement; only those meshes have winding correction and clockwise
  back-face culling enabled.
- `[newanim]` records and their origin commands are processed in configuration
  order. Origin-only records are valid. `anim_rot`/`anim_trans` use the
  converted local animation frame, `delay` is rate-based smoothing, and
  `maxspeed` limits movement per second. `[animparent]` composes parent
  transforms for body and wheel/detail meshes.
- When `MAN_DL05/Model/DL05.cfg` is available, the highest-detail `[LOD] 0.25`
  model block is rendered with driver-viewpoint mesh filtering
- OBJ texture coordinates follow the converter's existing V-axis conversion plus
  the final texture image-origin correction;
- MAN DL05 OBJ lateral coordinates are mirrored into the simulator convention so
  the modeled right-side exit remains on the vehicle's right
- TGA, BMP, PNG/JPEG, TIFF, and DXT1/DXT5 DDS
  texture data are decoded for model materials. Recognizable BMP, DDS, JPEG,
  PNG, TIFF, and TGA 2.0 signatures take precedence over filename extensions;
  legacy TGA files without a signature retain extension-based handling.
  Compressed DDS data keeps its compressed upload path even under another name
- OBJ `mtllib`/`usemtl` groups are rendered with their material textures;
  converter-generated texture extensions are resolved by filename stem
- Window meshes use a depth-write-disabled, controlled translucent glass pass
  until the original script-driven OMSI material stack is implemented
- Script-controlled `WerbungInnen` advertising overlays are skipped until
  texture-state scripts are implemented, preventing opaque white overlays from
  covering the glass
- Door meshes retain their opaque panels while `fenster_*` door glass groups
  render through a separate static translucent pass
- Opaque DXT1 textures preserve color-index 3 as opaque, preventing roof
  materials from becoming transparent and exposing interior geometry
- Texture lookup diagnostics are written to `OpenBus_textures.log`; entries are
  deduplicated and record loaded files, missing source files, and decode
  failures
- The visible chassis and wheels use the live ODE body position and rotation,
  including chassis pitch/roll, suspension travel, steering, and wheel rotation
- A red three-axis marker shows the aggregate mass-weighted center of gravity at
  the configured 1.0 m bus CG height
- The configured 11,500 kg bus mass includes the wheel and suspension bodies;
  the chassis body mass is reduced accordingly so the complete ODE assembly
  totals 11,500 kg
- Close the window to exit

The ground uses a world-space grid with highlighted ten-metre lines.

## CPU and memory profiling

Use `profile.bat` (Windows) or `profile.sh` (Linux) to launch an instrumented
build. The Linux script does not capture memory by default. Pass `--memory` to
run it under Heaptrack; install the `heaptrack` package if it is unavailable.
The Linux build uses `RelWithDebInfo` so allocation call stacks retain symbols.
Heaptrack's allocation capture runs for the entire application session. Its
output defaults to `openbus-memory.heaptrack` in the repository root;
`OPENBUS_MEMORY_TRACE_FILE` selects another path. Open the capture with
`heaptrack_gui` or inspect it with `heaptrack_print`.

For a lower-overhead memory capture, run `./profile.sh --memory-only`: this
disables automatic CPU trace recording, though F10 can still enable it. Run a
short scenario and close the application normally so Heaptrack can finish.
`./profile.sh --memory-only --raw` records raw Heaptrack data without running
the interpreter during the game; follow the conversion command printed by
Heaptrack before opening that capture. Deferring interpretation does not reduce
its memory requirements, and raw data can require substantial disk space.
Choose a different `OPENBUS_MEMORY_TRACE_FILE` to retain previous captures.

Map textures release their prepared CPU image after a successful GPU upload.
Concurrent scenery preparations share a decoded image while it is still needed;
the sharing index does not keep the image alive after its last owner releases it.
If the same texture is later needed with a different addressing mode, it may
be decoded from disk again. The initial map-load summary logs the number and
pixel-buffer capacity of prepared CPU images still held by the map loader;
these figures exclude GPU textures and images held by other owners.
The same summary includes scenery image decode attempts and shared-image uses,
which can help assess how often preparations avoided a duplicate decode.
Scenery key collection passes, path resolutions, and request batches are also
reported; collected tile keys are reused across preparation batches rather than
resolving every placement again for each batch.
The summary also reports scenery texture lookups versus resolutions and terrain
texture resolutions versus path reuses. Terrain paths are reused only within a
tile preparation; missing paths are resolved again rather than cached.

### Persistent vehicle geometry cache

The optional vehicle cache stores **only prepared vertex arrays** for one
ordered triangle group, after normal vehicle configuration and mesh parsing.
It does not cache whole vehicles, materials, animation, textures, GPU objects,
or per-instance state. A hit still parses and resolves the source assets. The
key contains the exact parsed positions, normals, UVs, colors and selected
triangle indices, plus geometry-schema/compiler identity. Invalid, non-finite,
oversized, incompatible or damaged entries use the source path instead. Builds
using fast-math, non-default rounding or an unsupported floating-point
architecture also fall back. The parsed geometry snapshot is checked again after
lookup/preparation; background publication uses that immutable snapshot.

This is **not a filesystem dependency manifest**. Bus/vehicle and model
configs, referenced configs/includes, mesh and bundle selection, OBJ material
libraries, CTC/appearance, material and animation definitions, loading options,
and texture resolution are not persisted by this cache. In particular it does
not record negative lookups for missing configs/includes, case-insensitive path
alternatives, model-root/parent/filename mesh candidates and OBJ/O3D/X
alternatives, `openbus.obx` or bundle entries, OBJ material libraries, CTC
choices, or texture candidates. Those decisions remain in the existing source
loaders. Existing in-process definition, parsed-mesh and display-list caches can
still return stale data after files change; a fresh process is needed to pick up
edits reliably. File changes during upstream parsing are not detected by the
geometry snapshot check.

The cache is experimental and off by default; set `OPENBUS_VEHICLE_RENDER_CACHE=1`
to enable it. Independent reads now share the cache lock, while publication and
budget maintenance remain exclusive. An earlier real-vehicle test observed lock
contention and slower warm preparation before this change; the revised path has
not yet been validated on a real vehicle, so do not assume a speedup.
`OPENBUS_VEHICLE_CACHE_BUDGET_BYTES` sets its disk
budget in bytes (default 5 GiB; zero disables it). Invalid settings or an
unavailable cache directory disable the cache and are logged. The directory is
`%LOCALAPPDATA%/OpenBus/Cache/VehicleGeometry` on Windows,
`~/Library/Caches/OpenBus/VehicleGeometry` on macOS, and
`$XDG_CACHE_HOME/openbus/vehicle-geometry` (or
`~/.cache/openbus/vehicle-geometry`) on Linux. Stop OpenBus before deleting
that directory to clear it. Source assets are not modified.

Entries and interrupted temporary files are accounted for when the cache is
used; oldest-written entries are evicted to make room. Replacement is skipped
unless both the old entry and its new temporary fit within the budget. A budget
reduced below an existing entry's size may still evict that entry to enforce
the new limit. A nonblocking
interprocess lock, exclusive temporary creation and atomic replacement prevent
cooperating processes from observing partially published entries. A busy cache,
disk failure or exhausted publication queue falls back to source preparation.
A busy lookup is not treated as a miss and is not published; a genuinely missing
entry may therefore require another load to populate the cache. A publication
that encounters a busy lock is also dropped rather than retried. Large budget
reductions may require multiple cache operations to finish eviction; each
incomplete operation falls back to source and adds no entry, and the cache can
remain above the reduced budget until maintenance completes. A background
publication makes up to eight attempts to finish maintenance, including brief
worker-thread retries after contention, before dropping it.
Cache hits, misses and stored byte counts are debug-logged; invalid entries and
publication failures are warnings, capped at 20 per process. Lookup and
snapshot work currently occur on the loading thread; encoding and publication
are queued to the asset worker pool. Cache benefit and loading-thread impact
have not yet been measured.

The Chrome CPU trace is separate. The Linux profiling script starts it
automatically unless `--memory-only` is set; other instrumented runs start
paused unless `OPENBUS_TRACE=1` is set. Press **F10** to pause or resume
recording. Holding the key does not repeatedly toggle it. Recording state
changes are logged.

The Chrome trace is written to `openbus_trace.json`; `OPENBUS_TRACE_FILE`
overrides its path. Pausing drains pending events and leaves a valid JSON file
that can be opened in Perfetto or a Chrome trace viewer without exiting.
Resuming adds to that file; paused time and scopes spanning a pause are not
recorded. Timestamps retain the real gaps between recording intervals. The event
limit applies across all intervals in the run. The first recording in a new run
overwrites the output file; starting paused does not touch it.

For automatic startup/loading captures, launch an instrumented executable
directly with `OPENBUS_TRACE=1`. This opt-in preserves automated benchmark
capture behaviour. Normal builds with `OPENBUS_ENABLE_PERF_TRACE=OFF` do not
record; F10 logs that a profiling build is needed.

`RenderLoop::draw` includes separate scopes for ground-height sampling,
collision debug rendering, the status HUD (text update, rasterization, upload,
and submission), and window-title updates. The HUD is the final overlay and
restores the scene's depth-enabled, blend-disabled, culling-disabled state
without querying the driver. Trace durations are CPU wall times, not GPU
execution times: driver backpressure can appear in a GL call or in
`RenderLoop::endFrame.present`. Its UI, presentation, and frame-pacing sleep
children distinguish overlay work, swap/presentation waits, and the explicit
frame-rate cap. Compare whole `main` frame times rather than treating a shorter
draw scope as an equal FPS gain.
`RenderLoop::updatePlayerVariables` includes passenger service, audio, scripts,
and traffic work as well as player variables. Its child scopes separate waiting
position refresh, passenger service and nearest-stop lookup, passenger mass,
vehicle sound updates, coin animations, and traffic wheel animations.
`RenderLoop::updatePlayerVariables.refreshPassengerWaitingPositions` and
`RenderLoop::draw.refreshPassengerWaitingPositions` distinguish the update and
draw call sites when checking for redundant refreshes.
`RenderLoop::draw.map.main`, `.reflection`, and `.typeFour` distinguish map
passes; the nested map culling scopes separate geometry and scenery candidate
construction from indirect dispatch. Scenery submission scopes are split by
render type to show which groups dominate. These scopes are inclusive and can
be omitted when shorter than the configured trace threshold; do not sum nested
durations. Tracing itself adds overhead, particularly for many short events.
Compute-culling dispatch scopes also split input validation, pre-dispatch error
clearing, saved-state queries, uploads, configuration, execution, the
post-dispatch error check, and state restoration. These are CPU wall times:
driver synchronization can be charged to an error or state query and is not
necessarily time spent executing that operation on the GPU.

For large-map startup, `MapConfigLoader::loadMapTile.readAndDecode` separates
file reading, decoding, and line splitting from the parent tile scope's parsing
self time. Scene indexing reports per-tile spline indexing, profile resolution,
map-wide scenery traffic paths, and network finalization. Its completion log
also reports spline profile lookups and unique asset paths; profile resolution
is reused per asset path during that indexing pass, including missing assets.
Map-wide scenery traffic indexing has child scopes for ordinary objects,
attached objects, and spline attachments.
Scheduled bus search has separate entry collection, complete-route, prefix
fallback, missing-checkpoint coverage, and diagnostic scopes. HOF auto-matching
separates loading each HOF from matching its routes.

Startup worker scopes may overlap each other and main-thread waits. Their
aggregate durations are not additive startup time: inspect the timeline by
thread and compare the wait and its contributing worker spans. As with other
trace scopes, these measure CPU-side wall time, including I/O and scheduling.

While tracing, the periodic `Physics collision profile` log breaks down
`dCollide` calls and hit pairs by wheel/static, chassis/static, wheel/pole,
chassis/pole, and other geometry pairs. These are counts over the logged
interval, not elapsed times; compare them with the timing trace when
investigating collision costs.

Traffic captures break `RenderLoop::updateTrafficDriving.vehicleMovement` into
actor collection and runtime advance.
`MapTrafficRuntime::advanceMapTrafficDriving` then reports route classification,
substep occupancy/claims, priority-pair arbitration, and actor movement stages;
actor movement includes following and obstacle projection, route lookahead,
junction admission, swept movement, and reservations. Use these nested spans in
Perfetto to find which part dominates vehicle movement time.

The Diligent scene trace separates opaque and transparent map-tile, map-scenery,
vehicle, and human passes, as well as transmap depth prepass and main-view
composition. These CPU scopes help distinguish scene preparation/submission
costs; they are not GPU timings.

Reflection work is grouped under
`RenderLoop::drawDiligentScene.reflections`. To reduce mirror work at higher
frame rates, increase
`OPENBUS_REFLECTION_INTERVAL` or set `OPENBUS_REFLECTION_MAX_FPS`; unlike trace
sampling, this also makes mirror images update less often.

AI traffic uses moving occupancy rather than fixed-distance blocks: following
targets account for leader speed, braking distance, and time headway, while
rolling junction claims and predicted crossing reservations protect merges and
intersections. Lookahead collision checks use spatial indexes for occupied
footprints and predicted movement reservations, then perform the full footprint
test on nearby candidates. Nearby candidates are checked in their original index
order, so the first conflict, yielding, and stall diagnostics match a full scan.

For a repeatable free-flow lookahead benchmark, run
`build-release-ninja\OpenBusMapTrafficRuntimeProbe.exe --benchmark-lookahead`
after building the `OpenBusMapTrafficRuntimeProbe` target in Release mode. It
reports average update time for 69 actors over 30 updates plus final distance
and speed totals for before/after comparisons. This synthetic case stresses
distant reservations; it is not a substitute for profiling a populated map.

`--benchmark-junctions` runs 72 actors through a 3×3 grid of junctions for 600
updates, so priority arbitration, junction admission and crossing reservations
are exercised. Besides the average update time it prints a `state_hash` of every
actor's distance, speed, junction wait, block reason and junction claim after
every update. An optimization that must not change behaviour should leave that
hash unchanged. `--benchmark-junction-substeps` uses the same grid with 80
updates of 0.2 seconds each, exercising four 0.05-second simulation substeps per
update. The `OpenBusMapTrafficJunctionSubstepProbe` regression compares combined
substeps with separate updates for actor movement, blocking and claims.

The focused T-junction regression simulates major-road through traffic and a
vehicle turning onto the minor road for 30 simulated seconds in 300 updates. It
checks vehicle clearance throughout and requires every vehicle to clear the
junction without stalling. Run it with
`build-release-ninja\OpenBusMapTrafficRuntimeProbe.exe --t-junction`, or select
the `OpenBusMapTrafficTJunctionProbe` CTest test.

Some traffic optimizations skip or defer route-sampling queries, for example
curve limits that cannot lower the target speed, or lazily computed arrival
windows. They are enabled only when every actor's route provably cannot fail to
sample. Otherwise `advanceMapTrafficDriving` evaluates those queries eagerly in
their original order, so a malformed route still raises the same exception at
the same update. The probe's malformed-route checks guard this behaviour.

## Loading benchmark

`benchmark_loading.ps1` runs the existing `build-ninja\OpenBus.exe` by default,
with `OPENBUS_BUS_CONFIG` set to MAN DL05 and benchmark mode enabled. Close the
application after each run finishes loading. It records the existing object-load
completion marker only; texture completion has no runtime marker. Per-run logs,
optional traces, and CSV results are kept under `render-benchmark-results`. Use
`-BuildDirectory`, `-BusConfig`, `-Map`, and `-Runs` to select the build,
vehicle, map, and sample count. The benchmark disables map and external AI
populations so the object-load measurement belongs to the selected bus. For
`-EnableTrace`, configure and build the `windows-clang-benchmark` preset; the
script rejects builds without tracing instrumentation and verifies that a trace
file was written.

## Repeatable render benchmark

Run `benchmark_rendering.bat` to build an isolated Release executable with
tracing enabled, then benchmark 720p, 1080p, 1440p, 4K, and 5120x1440. The
runner is `benchmark_rendering.py`, requires Python 3.9 or newer, and uses only
the standard library; set `OPENBUS_PYTHON` if `python` is not on PATH. The
runner performs five runs per resolution by default, in deterministic seeded
order; use `--runs 1` for a quick check or `--seed N` to change the order. After
building, the Python runner can also be launched directly with `python
benchmark_rendering.py`. Each run measures baseline rendering, user-facing
camera cycling, third-person zoom, driving controls, and dashboard interaction.
Benchmark mode currently creates a visible GLFW window, uses a fixed 60 Hz
simulation step, and disables VSync. Actual dimensions are checked and
mismatched runs are skipped before warm-up and measurement. Normal simulator
launches remain visible and retain the standard `build-ode` build. `profile.bat`
uses the separate `build-benchmark-ninja` directory for its tracing-enabled
benchmark build.

`--warmup-frames` is a total distributed across the five phases (60 by default,
12 per phase). Each phase is then measured twice per resolution run, with 120
fixed-step frames per visit by default (two seconds at 60 Hz), slowing camera,
zoom, steering, and dashboard-look progressions to half their previous rate. Use
`--phase-repeats` and `--phase-frames` to adjust those values. Results are
written to `render-benchmark-results/`. The `*_runs.csv` and `*_scopes.csv`
files record requested window, actual window, framebuffer sizes,
framebuffer/window scale factors, and flag any framebuffer that differs from the
requested resolution. `render_benchmark_frametimes.csv` reports one
measured-frame summary row per run, including average, p90, and p95 frame times
in milliseconds across all measured phases and repeats; the same metrics are
also included in `render_benchmark_runs.csv`. Percentiles use linear
interpolation over the sorted frame-time samples. Skipped runs remain in the run
and frame-time summary files with a status and reason but no timing metrics. Use
`--require-exact-resolution` to return a failure status if any run is clamped.
Benchmark runs always record every main frame even if
`OPENBUS_TRACE_SAMPLE_EVERY_N_FRAMES` is set in the parent environment. The run
and frame-time CSVs report measured frame summaries.
Set `OPENBUS_BENCHMARK_ASYNC_GPU_TIMING=1` to collect nonblocking GPU duration
queries during the measured scene draws. Per-phase log markers report attempted,
collected, dropped and still-pending samples; incomplete samples can bias
percentiles. Queries cover scene drawing, not presentation; elapsed GPU time can
include stalls and is not pure GPU busy time. Queries add measurement overhead.
Set `OPENBUS_BENCHMARK_GPU_PASS_TIMING=1` to measure reflections, main opaque,
main transparent, and composition passes with separate nonblocking duration
queries. This mode emits one aggregate p50/p95/p99, attempted, collected,
dropped, and pending count per pass across the measured phases; it disables
asynchronous whole-frame GPU samples.
The two main passes include map tiles, scenery, vehicle, and human draws.
Composition ends before presentation, whose CPU wait remains available in the
frame trace. Check pass sample counts and pending counts before comparing
timings. The `benchmark_rendering.py --gpu-pass-timing` option enables this
mode and writes the per-run values to `render_benchmark_gpu_passes.csv`; pass
queries add measurement overhead.
The separate `OPENBUS_BENCHMARK_GPU_TIMING=1` diagnostic waits for
GPU idle and must not be used to infer normal frame throughput.
Set `OPENBUS_BENCHMARK_COMMAND_COUNTS=1` to log per-phase Diligent draw calls,
pipeline sets, shader-resource commits and vertex-buffer-set calls. On Vulkan,
the pipeline counter excludes redundant sets of the already-bound pipeline.
These counters do not necessarily represent distinct GPU state changes.
Set `OPENBUS_MAP_AI_HOUR=23` in the parent environment to benchmark at night.
Set `OPENBUS_BENCHMARK_CAPTURE_DIR` to a directory to capture the standard
views once after warmup and before measurement. Captures overwrite existing
files with the same names, so use a separate directory for each run. They
render additional views and reflections before measurement and can affect
subsequent timing; use separate runs for performance comparisons. Asset
readiness can take a different number of simulation frames between runs, so
check `BENCHMARK_READINESS_FRAMES` and compare repeat-control captures before
interpreting image differences.
For static visual checks, `OPENBUS_BENCHMARK_SETTLE_FRAMES` adds up to 100000
baseline-camera render-only frames after warmup and before capture or measurement.
Physics steps and scripted simulation updates are skipped, but render state
and wall-clock variables still update. The log records the frame count; this
does not guarantee that asynchronous assets or shadow refreshes finish.
Use `--force-vehicle-spotlights` to force spotlight definition 0 on loaded
player and AI vehicles after their normal script updates; this benchmark-only
override measures vehicle-spotlight rendering, not the bus scripts' light
switch behavior. The player bus must define at least one spotlight.
Pass `--ai-bus-config`, `--ai-model-config`, and `--ai-count` together to add
an explicit AI vehicle pool (1-200); map-driven traffic remains separately
controlled by `OPENBUS_MAP_AI_COUNT`.
AI spotlight refresh scheduling defaults to 2/6/20 frames at 60/180 m
(near/medium/far). Configure it with `OPENBUS_AI_SPOTLIGHT_NEAR_METERS`,
`OPENBUS_AI_SPOTLIGHT_MEDIUM_METERS`, `OPENBUS_AI_SPOTLIGHT_NEAR_FRAMES`,
`OPENBUS_AI_SPOTLIGHT_MEDIUM_FRAMES`, `OPENBUS_AI_SPOTLIGHT_FAR_FRAMES`,
`OPENBUS_AI_SPOTLIGHT_APPROACH_MPS`, and
`OPENBUS_AI_SPOTLIGHT_HIGH_SPEED_MPS`. Approaching or high-speed vehicles
halve their distance-tier interval; light-state changes, braking/steering
changes, and physics-simulated vehicles refresh immediately when relevant.
AI spotlight refreshes are suspended for views outside their conservative
influence sphere, and resume immediately when the light becomes relevant again.
Other views, including reflections, are tested independently. The selected
settings are recorded in the benchmark CSVs, while `AI_SPOTLIGHT_SCHEDULE`
logs report observed average and maximum intervals.
Dynamic vehicle spotlight shadows are enabled by default when supported;
`OPENBUS_SPOTLIGHT_SHADOWS=0` disables them. The experimental atlas supports
up to 64 prioritized lights and adapts its update budget to frame rate. Cached
AI shadows and reflection coverage still require visual validation, and dense
scenes can incur substantial shadow-rendering overhead; see
[`Docs/LIGHTING_SCALING_BASELINE.md`](Docs/LIGHTING_SCALING_BASELINE.md).
`--trace-min-duration-us` can raise the trace scope threshold when a detailed
trace would otherwise hit the event cap; the selected threshold is recorded
with the benchmark results.
Use `--reflection-interval N`, `--texture-scale 0.5`, and
`--no-material-batching` to compare those configurations; all settings are
recorded in the run, frame-time, scope, and frame CSVs. Texture scale must be
between `0.25` and `1.0`; material batching is enabled by default.
The `*_frames.csv` file records one row per main-frame or selected
renderer-scope event, including timestamp, inclusive duration, and self time.
Nested calls stay separate so reflection draws are not accidentally summed into
a misleading per-frame total. The selected frame scopes include the Diligent
scene passes and frame-renderer callback.

The `*_scopes.csv` file groups Chrome trace scopes by phase and reports
occurrence count, summed inclusive elapsed wall time, summed self time, average,
and maximum duration. Durations are milliseconds converted from trace
microseconds; these are CPU-side elapsed scope timings, not GPU timings. Self
time subtracts the union of direct child intervals on the same thread, avoiding
double subtraction for overlaps. Raw per-run traces and logs are retained
alongside the CSV files.

## OMSI bus-file reference

The supplied OMSI examples are summarized in
[Docs/OMSI_BUS_FORMAT_REFERENCE.md](C:/Users/blane/Desktop/OpenBusTest/Docs/OMSI_BUS_FORMAT_REFERENCE.md).
It documents parser syntax, count-prefixed and terminated blocks, identity,
assets, scripts, cameras, physical data, axles, suspension, couplings, AI,
rail/trolley sections, and a minimal bus-file skeleton.

The CFG corpus is indexed in
[Docs/OMSI_CFG_FORMAT_REFERENCE.md](C:/Users/blane/Desktop/OpenBusTest/Docs/OMSI_CFG_FORMAT_REFERENCE.md).
Bus-only model construction is documented separately in
[Docs/OMSI_CFG_BUS_MODEL_REFERENCE.md](C:/Users/blane/Desktop/OpenBusTest/Docs/OMSI_CFG_BUS_MODEL_REFERENCE.md);
general surfaces, passenger cabins, paths, sounds, environment, AI/network,
controls, and metadata remain in
[Docs/OMSI_CFG_GENERAL_REFERENCE.md](C:/Users/blane/Desktop/OpenBusTest/Docs/OMSI_CFG_GENERAL_REFERENCE.md).
The original CFG files remain in place so their relative paths continue to work.

The OMSI 2 map-package reference is in
[Docs/OMSI2_MAP_FORMAT_REFERENCE.md](C:/Users/blane/Desktop/OpenBusTest/Docs/OMSI2_MAP_FORMAT_REFERENCE.md).
It documents `global.cfg`, tile records and sidecars, Chrono variants, AI lists,
timetable files, parser limitations, and validation against the installed map.
