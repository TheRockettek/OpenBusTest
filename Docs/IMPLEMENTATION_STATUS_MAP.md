# Map configuration: incomplete support

Scope: `global.cfg`, tile `tile_<x>_<y>.map` records, terrain/ground-texture adjuncts, map scenery/attachments, Chrono variants, and road/rail `.sli` profiles. OpenBus loads a useful static subset, but this is not full OMSI map behavior.

## Real-world coordinate layout

Plain maps retain the 300 m grid. For `[worldcoordinates]` maps, OpenBus currently
uses the approximation `(40075016.69 / 65536) / cosh(2 * pi * row / 65536)` for
row-edge width. A bounded decompilation trace instead shows the native tile helper
computing `(40075016.69 / 65536) * cos(atan(exp(2 * pi * row / 65536)) - pi / 2)`;
the tile-loader input normalization and row-plus-one edge lookup are statically
traced, but the absolute world origin and runtime geographic interpretation are
not. The traced angle formula maps finite inputs into (-90, 0) degrees, unlike
the conventional inverse-Mercator expression; a different coordinate convention
or an additional transform remains possible. The formulas differ materially,
and substituting the traced helper directly breaks the existing Bristol
cross-row road-join probe. Keep the current
approximation until its coordinate frame is reconciled against OMSI runtime
behavior. A tile's authored horizontal span is the mean of its lower/upper edge
widths; its height is the upper edge width.

OpenBus uses the median tile row's mean width for a continuous, map-specific
runtime grid. Each tile's authored horizontal coordinates and mesh geometry are
scaled onto that grid separately in X and Y. Terrain, water, scenery, attachments,
road rendering/collision, traffic, entrypoints, culling, and streaming use the same
grid. Heights and authored spline distances remain in metres. This is a fixed-grid
approximation of the native camera-relative tile layout, not a geographic reprojection
of every mesh vertex or an exact replica of the original renderer.

## Distant terrain

The renderer streams map-authored terrain tiles out to three tiles beyond its
normal detailed-tile radius. Tiles in that outer ring use reduced terrain mesh
sampling, retain the authored tile edges and texture data, and omit roads and
water. Only tiles present in the map definition are eligible; no terrain is
fabricated beyond map bounds.

Tile indices and large global runtime coordinates are retained; there is no origin
rebasing. Double-precision world calculations and tile-local float GPU road vertices
avoid losing road-edge detail at large northings. Nearby reciprocal road endpoints
still share a seam frame, reconciling small authored/projection discrepancies.
`OpenBusMapCoordinatesProbe` covers Bristol cross-row joins, projected traffic/scenery,
attachments, terrain/water, collision, inverse conversion, and GPU vertex precision.

## Scenery model vertical-position check

`OpenBusMapModelPositionCheck <OMSI-root>` scans direct child directories of
`Maps`; add `--map <map-directory>` to check one map or
`--terrain-tolerance <meters>` to adjust the warning threshold. The check is
game-independent and uses the map placement, terrain, first-LOD O3D geometry,
and authored spline elevation data. In addition to terrain clearance, it
compares model vertices with nearby sampled spline centerlines: surfaces with
at least five nearby vertices and at least three (or 5% of those vertices)
within 1 m vertically are reported as `SPLINE_ALIGNED`. This prevents raised
roads and junctions that agree with the authored road elevation from being
reported as floating merely because they are above terrain. It is evidence of
alignment, not proof of the rendered mesh or native behavior. Remaining
terrain-clearance above the configured threshold is reported as potentially
floating; clearance below its negative is potentially buried. Terrain-hole
directives, missing assets, or unavailable visual geometry remain inconclusive
when no spline match resolves the placement. A terrain-hole result is not a
claim that the hole should be rendered or that the model is misplaced; native
terrain-hole behavior is not implemented.

The Berlin-Spandau scan identifies a likely height-mode mismatch in
`Kreuz_MC`: an `Einm_Brunb_Whv` placement has authored Z 33.2, its SCO has no
`[absheight]`, and sampled ground at its origin is 33.2 m. The current
terrain-relative transform therefore places the origin at 66.4 m, with decoded
surface vertices about 33.3 m above terrain and 33.3 m above nearby spline
elevations. Its vertices do not align with any spline within the checker's
12 m horizontal search radius. The representative
`Kreuz_RUE` `Einm_Bahnstr_Bahnstr` has `[absheight]`; its mesh clearance is
approximately -0.15 to +0.13 m. It also declares `[terrainhole]`, so terrain
clearance alone cannot establish its rendered appearance.

Static Ghidra tracing of the installed `Omsi.exe` confirms the native height
mode distinction. `LoadComplexMapObjectFromFile` (`0x007B432C`) recognizes
`[absheight]` and sets the scenery configuration flag. The native tile-object
placement path (`0x0079BF4C`) and tile refresh path (`0x0079CC30`) check that
flag: when it is absent they require terrain data, query terrain through
`0x007AB6AC`, and apply a terrain-derived vertical adjustment; when present,
they skip that terrain adjustment. This supports the same broad
absolute-versus-terrain-relative contract as OpenBus. The native code uses a
terrain intersection path, while OpenBus currently samples the decoded terrain
grid, so exact numerical parity of those paths is not established.

The supplied all-map report has 155 Berlin-Spandau floating candidates: 154
placements across 85 unique `Kreuz_MC` SCO files and one
`Buildings_RUE\Omnibushof_S_1.sco` placement. All 86 candidate SCOs declare
`[surface]` and none declares `[absheight]`. Their authored Z values often
match sampled ground height, making the current terrain-relative result
suspicious without establishing that the source placement is wrong.

The surface-height compatibility rule is enabled by default. Set
`OPENBUS_MAP_SURFACE_HEIGHT_FALLBACK=0` to restore the previous behavior. For
`[surface]` placements only, it uses authored Z directly when authored Z
matches sampled terrain within 5 cm and terrain magnitude exceeds 1 m. Explicit
`[absheight]` remains authoritative; other terrain-relative placements are
unchanged. This remains a heuristic rather than established OMSI parity.

The supplied report matches 146 Berlin-Spandau placements and 226 placements
across 15 maps under this rule; the alternative height is spline-proximate for
145 Berlin placements, but only 134 have mesh clearance within 0.5 m of
terrain. The user reports that the Berlin junctions are visually resolved.
With the fallback disabled, the fresh checker reproduced the baseline. With
the default enabled, Berlin changed from 155 to 11 potentially floating, 46 to
59 spline-aligned, and 45 to 177 terrain-aligned placements; the cited
`Einm_Brunb_Whv.sco` placement is no longer reported as floating. Across all
69,832 placements, potentially floating changed from 1,223 to 1,024,
potentially buried from 62 to 47, spline-aligned from 40,384 to 40,403, and
terrain-aligned from 27,700 to 27,898. The checker still exits with findings;
Vienna_2005_Line_24A also remains incomplete because its `global.cfg` has no
`[map]` tile records. Other-map visual validation and `[terrainhole]` behavior
remain open.

Before this rule was enabled, the scan of 48 installed map directories checked
69,832 surface placements: 40,384 were spline-aligned, 27,700 were terrain-aligned, 1,223
remain potentially floating, 62 potentially buried, and 427 cross terrain
relief. Another 21 placements were inconclusive due to terrain-hole directives,
14 lacked terrain samples, and one lacked visual geometry. Twenty-four maps
had incomplete positioning inputs; Vienna_2005_Line_24A has no `[map]` tile
records. The remaining floating candidates include 155 in Berlin-Spandau,
including the cited `Kreuz_MC` placements. These are diagnostic candidates,
not confirmed visual defects, and the scan exits nonzero when findings or
incomplete inputs remain. Other high-count candidates include elevated
`Grande Porto 2022` shelter-roof sections, `Project_Numazu` scenery, and
Yorkshire road signs, illustrating why terrain clearance alone must not drive
automatic runtime corrections.

## Partial or unimplemented global/map records

| Keyword / data | Status | Current boundary |
| --- | --- | --- |
| `[map]`, `[entrypoints]` | Active subset | Tile inventory and spawn selection work; duplicate tile rows are warned and aliased to the first tile. |
| `[description]` | Active UI subset | Parsed multiline map text is shown in a bounded, scrollable panel for the selected map in the startup menu; installed-map visual verification remains open. |
| `[groundtex]` and per-tile `.map.<index>.dds` | Partial | Base textures, per-tile alpha masks, and each record's repeated detail texture are rendered. Suffixes 1..N-1 map directly to non-base records; terminal suffix N maps to record N-1 for maps such as Cotterell. Seasonal selection and other source index conventions remain unverified. Some add-on `.dds` files contain BMP data; texture loading detects this by file signature. |
| Global metadata (`[description]`, `[NextIDCode]`, `[worldcoordinates]`, `[dynhelperactive]`, `[realrail]`, `[LHT]`, `[AIPriorityScheduled]`, `[backgroundimage]`, `[mapcam]`, `[moneysystem]`, `[ticketpack]`, `[repair_time_min]`, `[years]`, `[realyearoffset]`, `[standarddepot]`, traffic-density records) | Partial runtime | Values/flags are retained. Absolute paths in the second `[backgroundimage]` field are checked, decoded, and inventoried as image dependencies; relative path resolution and background-image rendering remain unsupported, and other field meanings are unverified. Automatic player HOF selection prefers a usable installed HOF matching `[standarddepot]`; duplicate names prefer a unique HOF in the selected bus folder or a unique route match. Missing/ambiguous names warn and retain the existing automatic-matching fallback; manual and no-HOF choices are unchanged. `[AIPriorityScheduled]` defaults to 1, accepts 0..255, and limits scheduled road-AI bus departures to `.ttl [priority]` values in that range; lower numeric priorities receive the first bus-pool allocations. This follows the traced native scheduled-road-vehicle branch, not the separate human-population update path; train applicability is not established, and the separate OpenBus rail follower does not use this setting. Ticket-pack and currency references load ordered ticket names/prices and coin denominations into the script macro state; coin models are retained but not rendered. `[LHT]` determines the signed lane convention when a non-zero actor offset is requested; automatic traffic follows the authored path with no extra lateral offset. Road and passenger density points are sampled with linear interpolation and endpoint clamping, then used to scale separate road-vehicle and human target counts. `[AIPassFactor]` (default 100) scales passenger-density results for human targets and maximum-pool reservation; native group/state factors and association behavior remain unsupported. Human targets use a preallocated pool and safe off-screen admission/retirement. The base counts default to 200 road vehicles (`OPENBUS_MAP_AI_COUNT`, 0..1000) and 8 humans (`OPENBUS_MAP_HUMAN_COUNT`, 0..200); target schedules are re-evaluated at integer simulation-minute and weekday-mask changes. There is no fixed cap on scaled targets, so large density multipliers can request large pools. Absent density data falls back to factor 1.0. This is not native parity: native second-value units and update cadence are unverified, and curve validation, endpoint flags, and missing-curve behavior remain unpaired. Other unknown global sections are warned and preserved. |
| `[useLowAIList]` | Active subset | The selected map AI-list file follows the native four-file precedence order, preferring the low-list variants when the marker is present; absent files are skipped. |
| TTData `.ttl` `[priority]` | Active subset | Numeric priorities are aligned with each course departure and feed `[AIPriorityScheduled]` filtering and bus-pool ordering. This mirrors the statically traced native priority-byte mapping; exact allocation/runtime parity has not been compared against OMSI. |
| `.sli [path]` type `2` and scenery `[path]` type `2` | OpenBus route-network interpretation | Installed rail profiles and tram-junction scenery contain type-2 paths; OpenBus retains them as directed track lanes, joins them across map splines and scenery junctions with the existing lane graph, and exposes rail route/entry-lane queries through `MapRenderer`. A separate OpenBus route-motion primitive applies normalized throttle/brake inputs, endpoint stopping with an optional vehicle-footprint margin, and closed-route wrapping; its acceleration parameters are caller-supplied and are not native OMSI physics. The app can load one listed `.zug` AI consist and move its ordered vehicles together over a sufficiently long rail route using fixed spacing and OpenBus-only speed tuning. Its model-level runtime derives unit offsets from configured lengths, keeps the full consist within the route, wraps trailing-unit samples on closed loops, and accumulates actual distance for wheel animation. A shared vehicle-footprint helper is used by both tram and AI rail asset admission. `OpenBusRailVehicleRuntimeProbe` covers the model geometry and motion, while `OpenBusRailConsistIntegrationProbe` verifies parser-to-motion integration; neither covers rendered runtime behavior. On foot, the spawn UI loads one `.ovh` player tram only when a discovered route fits its longitudinal footprint and clearance; open-route placement and stopping preserve half a vehicle length at each end. W accelerates, S brakes, and unavailable input applies the service brake; the camera follows, and the control panel reports speed and route progress. This remains kinematic OpenBus-only behavior without a tram drivetrain, ODE coupling, collision interaction, train dispatch, or consist flags. Native parsing/consumption of `.sli [path]` and the scenery path-type meaning are not confirmed, so neither rail runtime is established OMSI parity. Generic spline cross-sections and scenery meshes remain rendered by existing paths. `[rail_enh]` remains recognized but unsupported. |
| Train consist files (`.zug`) | Parsed, asset-validated, and partial OpenBus route runtime | Ordered consist references and their adjacent `0`/`1` values are retained; `.ovh`/`.bus` references continue through vehicle-asset validation, while named references are preserved without being treated as paths. The app can register one valid listed AI consist on a discovered rail route, derive fixed unit offsets from configured bounding boxes or, when absent, the model-Y span between both authored coupling anchors, fit the consist within the route, and move its vehicles in listed order. Trailing units wrap correctly across closed-route seams; open-route motion stops with the lead unit's footprint inside the endpoint and then retires the consist. Runtime registration logs line-specific parser diagnostics and rejects the whole consist when malformed records or unsupported sections are present. `OpenBusRailVehicleRuntimeProbe` exercises layout, endpoint lifecycle, closed-route sampling, and wheel-travel accumulation at the model level; `OpenBusRailConsistIntegrationProbe` follows ordered `.zug` entries through both bounding-box and coupling-anchor dimensions into consist motion and verifies route-pose conversion to vehicle placement, without interpreting flags. A short Bad Kinzau 3 benchmark successfully registered the four-unit `Flirt.zug` consist from the installed map list. Registration and per-frame rail motion are split into focused app translation units. The spacing is not native coupling: value semantics, train service scheduling, ODE movement/coupling, collisions, renderer/draw integration coverage, and player operation of `.zug` consists remain unresolved. The separate `.ovh` player-tram route control is also OpenBus-only, not native OMSI parity. |
| `ailists.cfg` and variants, `unsched_vehgroups.txt`, `drivers.txt`, `.hum` | Partial runtime | `[useLowAIList]` selects among `ailists.cfg`, `ailists_#upd.cfg`, `ailists_#low.cfg`, and `ailists_#low_#upd.cfg` with the native low-list preference and existence fallback. Other AI-list data and runtime boundaries: `[aigroup_2]` `.bus`/`.ovh` references and complete group payloads, `unsched_vehgroups.txt` group order, `[aigroup_depot]` depot/HOF associations with linked bus-type `.bus` references and assignment payloads, and map-local `.hum` driver model paths are retained. When `unsched_vehgroups.txt` is present, its named groups and order explicitly select road-traffic vehicle groups and provide the shared indexes for population schedules and path rules; the `<aigroup-name>` template placeholder is ignored, and aliases such as `Normal`/`NormalCars` and `Commercial`/`Commercials` are matched by name. For each path-rule property, a group-specific value overrides group 0's value, which is used before the global path default. Without that file, the legacy recognized road group names and ailists order remain the fallback. Configured vehicle types continue to feed map-path access rules. Scheduled buses use bus-type `.bus` references only when a route can start at the first timetable checkpoint, follow the complete ordered spline/path sequence, and stop at the timetable endpoint; no random or partial-route fallback is used when the authored route cannot be represented by the map lane graph. Parsed `.ttl` departures are honored across midnight and partitioned across pool buses without duplicate assignment. Vehicle entries require a connected continuation, and vehicles retire at open route ends. Runtime vehicle routes subdivide non-elevated road splines longer than 10 m after spawn candidates are selected; pieces retain the source spline geometry, IDs, and signal only at the original route start. These subdivisions provide route geometry only; spline boundaries do not create traffic-control blocks or merge reservations. Elevated splines and authored scenery junction paths remain intact, and subdivision does not alter lane connectivity or join overlapping splines. Human actors use valid `drivers.txt` `.hum` configs, authored human-path offsets/heights, and the first static model LOD with available textures. Configured AI road vehicles also render their `.hum` driver at the parsed `drivpos`, with missing model files or usable driver seats diagnosed and skipped; seated pose and animation are OpenBus approximations. Native driver animation and live-map visual validation remain open. `[links]`, `[walk_param]`, `[voice]`, and `[mass]` behavior remain unsupported. Pedestrians wait for non-green phases (states other than 6-8) on scheduled crossing paths and avoid occupied vehicle/pedestrian footprints; avoidance is kinematic, not physical collision response. `OpenBusMapTrafficRuntimeProbe` covers isolated-entry rejection, route-end retirement, signal waiting, sidewalk offsets, rule filtering/density/speed/priority, automatic roundabout detection and maximum-priority override, junction traversal/progress, and pedestrian/vehicle yielding. |
| Map traffic asset loading | Partial runtime | AI vehicle instances and script source loading run through the asset worker pool; a vehicle is not eligible to spawn until its worker task completes and main-thread script initialization succeeds. Vehicle and human mesh parsing and human texture decoding use asynchronous asset requests. Diligent Vulkan buffer/texture uploads and script initialization remain on the render thread; vehicle/model configuration parsing remains synchronous. |
| AI traffic diagnostics | Runtime | Routine vehicle queue, spawn, unload, and junction-entry messages are suppressed. A one-shot stuck diagnostic is logged after 15 seconds without route progress, except while stopped at a detected non-permissive signal or queued behind the player or an AI bus; the message includes spline, junction-path, curve-speed, junction-wait, blocking-constraint, and world-position context. A road vehicle that never moves from its spawn candidate rejects that candidate and retries elsewhere when another candidate exists; vehicles that moved before deadlocking retain the existing removal behavior. |
| Parked-vehicle following | Runtime | External vehicles aligned with an AI route are treated as stationary leaders with a braking-distance speed target and a 1 m standstill gap. They do not block junction entry when there is enough room to clear the junction and queue behind them; otherwise traffic waits before entering. |
| SCO `[traffic_lights_group]` / `[traffic_light]` / `[phase]` | Partial runtime | Fixed-cycle schedules and native-format conditional `[traffic_light_stop]` / `[traffic_light_jump]` controls are parsed and attached to vehicle and pedestrian paths through `[use_traffic_light]`. Per-placement controllers aggregate AI, pedestrian, and player requests using `[approachdist]`; `if_request=1` is active with no request, while `0` is active when a request exists. Stops hold the shared cycle clock and jumps move it to their target. A zero group cycle falls back to the longest configured light schedule, and the initial cycle position uses the selected map start time. AI actors yield for red, red-yellow, and yellow phases (states 0-5 and 9-11), while green (6-8) and dark (12) are permissive. Unconfigured time at the end of a cycle retains the final configured phase. Signalized scenery instances publish the active phase through `trafficlightphase` for their scripts/visibility variables. Regressions cover red/green/dark vehicle behavior, cycle wrapping and time-of-day initialization, request-driven stops/jumps, and player approach-distance requests. Stop position is inferred from the linked path start; native stop-line placement, model-specific lamp animation, and OMSI parity remain unverified. |
| AI road/pedestrian density transitions | Partial runtime | Preallocated AI vehicles and pedestrians are retired only when off-screen; density increases admit actors only at clear off-screen entry positions. Map AI vehicles spawn only from active entry tiles, are hidden and simulation-paused outside the active tile window, and are excluded from pedestrian obstacles and signal/junction actor updates while paused. If an individual road vehicle cannot find an off-screen spawn for 60 seconds, its next admission search may use a visible position, while still enforcing active-tile, moving-player front-zone, and collision-clearance checks; `OPENBUS_MAP_AI_SPAWN_VISIBLE=1` opts into visible road spawns immediately. Inactive pedestrians advance invisibly on their routes while waiting for a safe admission point. Pool capacity remains fixed at startup, and native density semantics are unverified. |
| AI vehicle status HUD | Runtime | The on-screen status HUD reports the current number of spawned map AI vehicles, including road traffic and scheduled buses. |
| F2 spline debug overlay | Runtime | Road paths are colored by priority (0 purple, 64 blue, 128 green, 192 yellow, 255 red), with a matching ImGui legend; human paths are magenta. Orange squares mark unconnected directed starts and red Xs mark unconnected directed ends; connected endpoints have no marker. Yellow ticks mark eligible straight-road subdivisions. Traffic-light schedule diagnostics are shown in an ImGui panel. |
| Junction movement arbitration | Partial runtime | Traffic uses rolling local swept-path reservations, not whole-spline ownership. The preview covers three seconds at current speed plus body length, or braking distance plus clearance, with a 15 m planning minimum; physically held vehicles reserve only their current footprint. Red signals clip predictions at their stop line, and green rebuilds them. Distinct movements compare arrival windows, overlap, vertical separation, and authored priority; the first relevant conflict determines the yield point, including crossings partway along long junction paths. Approaching priority is inherited by physical distance along the approach rather than by a fixed number of route pieces. Equal-priority, uncommitted straight crossing approaches provisionally give precedence to the vehicle approaching from the right; after either actor has waited 3 seconds, existing turn/speed/arrival/wait tie-breakers resume. All committed vehicle turns use 0.15 m clearance from external vehicle footprints instead of the normal 0.5 m; actual footprint overlap remains blocked, and non-turning traffic retains its normal clearance. Ordinary same-direction road flow uses following and is continuous across spline joins. Compact junction groups retain entry/exit-clearance admission so vehicles do not queue across a small box; long paths do not expand lookahead to their far endpoint. Grouping accumulates short road connectors across arbitrary route splits. F2 displays the rolling local claim extent. Regressions cover turning-vehicle clearance without footprint overlap, distant queues on 200 m junction paths, clear local merges into long occupied downstream splines, stopped vehicles not claiming distant crossings, priority within long paths, default straight-crossing right-of-way, harmless path-partition invariance, red/green interaction, occupied-crossing protection, and existing following/deadlock cases. Native right-of-way and live-map deadlock behavior remain to be validated. |
| F2 traffic behavior overlay | Runtime debug view | In addition to road/human paths, F2 shows x-ray occupied footprints, three-second route predictions, junction claims and reservations, junction/signal stop bars, and lines to active blockers. Traffic-light heads are labeled with their scenery object, linked junction/controller object, light index, current phase, and stop/go/clearance/dark state; the F2 panel lists the same link and phase. AI body colors distinguish clear movement, following, junction yield, crossing reservation, signal/obstacle blocks, junction occupancy, and deadlock. The HUD reports active counts by behavior and the slowest blocked vehicle's spline, reason, current/target speed; only active-tile traffic is drawn. |
| F11 tile-boundary overlay | Runtime debug view | Draws the active streaming tiles' terrain-following outlines in green. Tiles without loaded terrain use the nearby terrain height, or the player placement height, as a fallback. |
| Tile `[terrain]` / `.map.terrain` | Partial | Static terrain sidecars are loaded and rendered. Dynamic terrain variants are not. A listed tile without a terrain sidecar has no terrain mesh. |
| `[water]` / `.map.water` | Provisional visual rendering | Each sidecar surface is rendered as a translucent, tile-wide quad. Sidecar heights are interpreted as SW/SE/NW/NE, consistent with the shared edges of neighboring HK West Kowloon tiles. Traffic lane segments with sampled path heights less than 0.25 m above a water surface are excluded using the same corner order. Multiple surfaces per tile, exact material/opacity, and native OMSI visual parity are not verified. Water still does not participate in player-vehicle collision. |
| `.map.LM.bmp` | OpenBus static terrain-lightmap approximation | Each present sidecar is bound as a terrain nightmap with a separate UV scale derived from the terrain grid intervals, so it spans the tile independently of ground-texture repeats. It follows environment brightness. Native UV/use semantics and representative visual parity remain unverified; runtime generation for `[variable_terrainlightmap]` and terrain edits remain unimplemented. |
| `[variable_terrain]`, `[variable_terrainlightmap]` | Parsed only | Marker presence is reported; runtime terrain edits and dynamic lightmap generation are not implemented. |
| `[rule]`, `[kill_rule]` | Partial runtime | Four-field rules are associated with their original `.sli`/`.sco` path index and `unsched_vehgroups.txt` group index. Speed limits, positive/zero density weights, priority (strict, with wait time only ordering equal priorities, after committed junction-path actors are given clearance), `no_cars`, `bus`, `trucks`, and `overtaking_prohib` are applied to unscheduled vehicle route selection and driving. A path with zero density for every configured group is also excluded from scheduled-bus routes and spawns. Kill records clear the matching rule for that path/group. Scheduled buses otherwise bypass unscheduled access/density filters. Overtaking is not implemented, so no vehicle currently changes lanes to overtake. `unsched_trafficdens.txt` hourly group/day curves control the aggregate population, startup pool composition, and dynamic per-group active targets; actors are admitted or retired only at safe off-screen entries. The fixed startup pool reserves separate group maxima, and the initial density class uses the selected simulation calendar. Omitted weekday masks are ignored, and the first non-empty matching curve populates each day class, matching the static native trace. Exact-date `[holiday]` entries in `Holidays.txt` select the Sunday class; date-range `[holidays]` records remain diagnosed but unapplied. `OpenBusMapUnscheduledTrafficDensityProbe` covers precedence and holiday selection. Group-factor semantics and actor-count parity remain unverified. |
| `.map.terrain_0.rdy` | Inventoried only | Paths/presence are detected; payloads are not decoded/applied. |

With `OPENBUS_MAP_AI_SPAWN_DIAGNOSTICS=1`, road spawn admission logs report
`vehiclesAtTarget` for inactive vehicles whose road group (or shared road
population) is already full. Such vehicles do not scan spawn candidates.
`lowerPriority` counts candidate poses skipped after a better-scored clear candidate
was found; scoring combines player proximity, nearby traffic, SCO junction paths,
approaching signal stop lines, and a modest preference for network entry lanes.
`visible`, `obstructed`, and `clear` count checks actually performed,
not every candidate on the route. Search counters describe the most recently
consumed worker plan. Road and due scheduled-bus spawn searches run on the AI
worker using a snapshot; planned positions are reserved within each batch so
later proposals can select different clear positions. Proposals are revalidated on the main thread against
current population targets, tile, camera, player and clearance state before
admission. Scheduled-bus waiting diagnostics describe the worker snapshot.
Only one population plan is in flight, and the worker alternates
population planning with pending movement ticks. `MapTrafficWorker::populationPlan`
and `MapTrafficWorker::populationSpawnSearch` trace the offloaded work; planning
time also contributes to the worker's adaptive simulation-rate budget.

## Tile placement and attachment records

| Keyword / family | Status | Current boundary |
| --- | --- | --- |
| `[object]` | Partial | Static supported scenery placement is active. Counted placement labels feed label-oriented inline SCO text-texture slots, visible only on the authored front face; label/slot ordering is inferred and native OMSI visual parity remains unverified. `[crashmode_pole]` objects use streamed kinematic capsule collision and visible bending/breaking; pole contacts with static scenery or other poles are filtered, while bus impacts remain active. Hinge/fall dynamics and broad live-map validation remain incomplete. Chrono object replacement/deletion/relabeling is a supported subset; spline selectors and native parity remain incomplete. |
| `[spline]`, `[spline_h]` | Partial | Road centerlines, elevation, cant, and a subset of profile rendering are active. Full OMSI geometry/material semantics and visual parity remain incomplete. |
| `[splineAttachement]` | Partial | Version-14 records use three-axis rotation and a tilt flag; the parser retains these fields and counted strings, and passes strings into per-instance scenery setup. Controlled OpenBus fixtures render script-driven alpha and bitmap text from those strings. Placements follow unique reciprocal spline links across tile boundaries. An installed Cotterell audit reproduces seven unplaced regular attachments: their local indexes, transforms, and owner geometry are valid, but their requested distances exceed currently reachable linked-spline ranges. For owner spline `11651`, candidate `15408` has endpoint geometry and chain offsets matching within micrometres and covers all three requested distances, but both reciprocal link IDs are zero. Ghidra confirms the parser and separate spline/object refresh paths but does not establish whether OMSI infers missing links; no fallback is applied. The remaining four rows have no verified compatible continuation. Native placement parity and exact source-data semantics remain unverified. Map-wide indexing retains spline attachments with SCO traffic paths even when no `[attachObj]` references them; the unreferenced-attachment probe verifies an attachment road lane before streaming. Its off-window SCO-only human-path control verifies a pedestrian journey can start from an indexed scenery path and retains object, tile, and path identity. Streamed human-path lanes also retain this metadata. An Adstow runtime startup built the map-wide network with 7,680 lanes, but did not isolate the four barrier routes or validate vehicle traversal/signals. A Westcountry3 probe prepared real human debug paths; three tested starts lacked spline candidates within 2 m, while nearby spline and ordinary-object SCO journeys succeeded. Missing/ambiguous IDs, invalid geometry, or chains without a usable owner still produce no placement. Native placement and rendered text parity remain unverified. |
| `[splineAttachement_repeater]` | Partial | Native refresh uses the second value as the starting row, a single-precision interval/range, and an exclusive bound of 1,000. OpenBus uses doubles and a 4,096 bound, and passes counted strings into per-instance scenery setup. With editor mode off, the inspected native path searches linked objects only in the current tile and stops before placing a row on another tile. The editor's inspected cross-tile generation path initializes a new repeater's tilt off rather than copying the source flag; serialized repeaters retain their own flag. A controlled OpenBus rendering fixture confirms overlapping poses when both source tiles are active and single poses when either source tile is active. Live OMSI parity, master lookup, and fallback remain unverified. |
| `[attachObj]` | Partial | Static parent-ID lookup and ordered `[new_attachment]` composition work across map tiles. Missing parents/anchors, ambiguous IDs and cycles are skipped; a controlled fixture shows that a regular/repeater pair sharing an ID prevents a child from resolving. Script-variable behavior is not provided. |
| `[varparent]` | Parsed/validated only | Current records use a nonnegative parent ID; older tile versions contain an additional pair of values whose meaning is unresolved. General scenery script-variable inheritance is not implemented. This identifier is not treated as an attachment placement ID. |
| `[spline_terrain_align]` | Provisional | OpenBus tilts marked scenery and spline-attachment placements to the sampled terrain normal. Native refresh can register marked runtime objects for a gated terrain-hole-related polygon path; equivalence and other effects remain unverified. |
| `[spline_terrain_align_2]` | Parsed only | The native format expects an integer from 0 to 255 associated with a spline record. OpenBus preserves the value but does not apply it; its geometric effect remains unknown. |
| Chrono `[selobject]`, `[selspline]`, `[delete]`, `[typ]`, `[relabel]`, `[rule]`, `[kill_rule]` | Partial | Inclusive date-ranged variants load as overlays on the base tile; all active scenario tiles merge sequentially in sorted config-path order, with same-ID records replaced and new IDs appended. `[selobject]` can delete, change type, or relabel unique scenery, attached-object, and spline-attachment IDs. `[selspline]` can change a unique spline's asset and append selector rules. Deletion is applied only to splines with no links, local inbound references, or attached placements; remaining attachment indexes are shifted. Linked/attached deletes are reported and skipped, and cross-tile references are not checked. Reapplying a date restores base tile/sidecar references and clears prior overlays. Native overlap precedence and full OMSI parity remain unverified. |

## Road profile `.sli` files

`[texture]`, `[profile]`, and `[profilepnt]` support a subset of static road-strip rendering, including straight and signed-radius centerlines. `.sli` `[path]` payloads retain their path-type code, lateral/height offsets, and direction (0 forward, 1 reverse, 2 bidirectional). Installed `invis_street.sli` and `invis_human.sli` use type codes `0` and `1` respectively; this inferred mapping separates road-vehicle and human route networks. Road vehicles use authored lane positions and directions rather than centerlines. Humans traverse type-1 routes and render configured `.hum` model meshes/textures; `.hum` and model CFG parsing, mesh parsing, and texture decoding run asynchronously, while Diligent Vulkan uploads remain on the render thread. Native walking animation and complete OMSI traffic behavior remain unverified. `[nocollision]` suppresses spline collision geometry without removing renderable sections. Known gaps include:

- Spline `skewStart` / `skewEnd` fields are applied as longitudinal shear per lateral distance in rendered/collision road geometry. At linked corners, when the authored endpoint axes already align (as in Cotterell splines 518/519 with approximately `+1`/`-1` skew), the seam now preserves that shared parallelogram axis instead of adding a second automatic miter. The exact native unit convention and broader OMSI visual parity remain unverified.
- `.sli` `[halfcantwidth]` explicitly sets cant clamping width; absent or invalid values fall back to valid `[heightprofile]` lateral extents. The four `[heightprofile]` fields are retained, but a complete authored height-profile surface is not implemented. Native visual parity remains unverified.
- Road markings, texture/material variations, chain continuity, curved cross-section seams, and full banking/cant parity still need validation.
- Editor-only profiles are intentionally omitted; profiles with missing texture files can render untextured.

## Not a keyword gap

A `.map` file listed in `global.cfg` but missing its `.terrain` sidecar is absent source data, not an unimplemented terrain keyword. Likewise, duplicate placement IDs and missing referenced textures/assets originate in the map/add-on data; the loader reports or skips them rather than rewriting the installed map. These cases should remain distinct from unsupported runtime semantics.

## Evidence and related pages

Runtime AI routes subdivide only long, straight, non-elevated spline segments. Cuts are at 10 m intervals, at least 5 m from either segment end; curved splines and point-based junction paths remain intact to avoid heading snaps and cuts near merges. Turn-radius checks and route spawn validation use the subdivided route; spawn checks treat contiguous pieces of an authored spline as one span. Traffic-rule priority follows OMSI's lower-value-wins convention; group-specific priority is matched to the actor's unscheduled group, and wait age orders only equal priorities.

Implemented AI traffic enhancements are summarized in
[TODO.md](../TODO.md#implemented-ai-traffic-enhancements); remaining work is
tracked in the [AI traffic implementation checklist](../TODO.md#ai-vehicle-and-human-traffic).

AI vehicles use directed authored lanes, not spline centerlines or artificial out-and-back routes. The runtime samples the same lateral/height offsets as F2 and includes the same transformed scenery junction paths. Lane ends join compatible starts within 0.5 m horizontally and vertically. Road vehicles make seeded choices among straight/left/right movements; generic route inspection uses straight-first selection. Timetable bus candidate selection first constrains directed-lane routing to ordered timetable spline sequences, then falls back to up to 16 seeded routes for a complete sequence contiguous in either the timetable path or endpoint route. Per-vehicle minimum turning radii filter incompatible curves and discontinuous joins. Real loops continue forward, including routes that enter a loop after a one-way approach.

Traffic arbitration does not require the whole remaining spline to be empty. Moving vehicles reserve a rolling, braking-aware local window; a held vehicle contributes its occupied footprint rather than an imagined future traversal. Distant queues on long scenery paths therefore do not hold incoming traffic at the authored path start. Signals clip reservations at their stop line, and priority yields are positioned at the nearest relevant geometric conflict. Compact junctions still check room to clear their box. The deliberate exception is an overlapping, opposing single-lane junction corridor where vehicles cannot pass: entry is exclusive until the admitted vehicle's rear clears the shared portion. This exception compares opposing path geometry, not spline IDs or total spline lengths, and a vehicle waiting at red before the corridor cannot claim it. Synthetic tests cover both signalized and unsignalized opposing corridors.

Junction admission also applies to closed and entry-loop routes; planning distances can extend across the loop seam. Tail-clearance queries select the actual junction segment touched by the vehicle instead of accidentally extending a departed junction's claim through its outgoing road spline. Regressions cover both loop representations and expiry of multi-connector claims.

Only incoming lanes with no predecessor are spawn candidates. A preloaded
vehicle pool queues at those endpoints, starting at distance zero and zero
speed only when outside the main camera frustum, over 50 m plus its bounding
radius from the camera, and clear of vehicle footprints. Closed circuits and
internal spline joins are not spawn points. Density reductions defer removal
until off-screen. At an unconnected route end, a vehicle stops and remains
visible until that endpoint is outside the camera view and beyond the
spawn-distance threshold; it then returns to the endpoint queue. A map may
consequently run below its density target. Timetable-bus endpoint candidates
are filtered using each bus model's minimum turning radius and do not fall
back to mid-route spawns. `.ttl` departure minutes are linked to `.ttp` trips;
matched buses wait until the next due departure before being admitted,
including across midnight. If multiple pool buses serve a matched route, its
departures are partitioned across them without duplicate assignment.
Candidate generation constrains the directed lane search to timetable spline
sequences when possible, while retaining the seeded search as fallback.

Live Cotterell validation found three complete routes and seven explicitly
itinerary-inaccurate prefix fallbacks. Timetable-guided traversal recovered an
absent spline 10811 by following represented checkpoints in order, improving
U18/X18 origin coverage from 73 to 110 of 204 checkpoints. A genuine graph
break remains between spline 14280 and represented spline 14292; neither an
intermediary bridge nor unconstrained routes connect them. The nearest directed
lane endpoints are 23.99 m apart horizontally and 0.92 m vertically, with
heading alignment -1.0, so this is not a join-tolerance defect. A one-bus live
run validated line 12 dispatch from endpoint spline 14089 at timetable minute
483 through the open route end after 785.68 m. The remaining partial matches
are not timetable-faithful, and full schedule coverage remains unverified.

The driving controller plans bend speed with a 1.8 m/s^2 lateral-acceleration limit, accelerates at up to 1.6 m/s^2, and normally brakes at up to 3 m/s^2. It uses a 1.5-second following target, a forward-only 2 m standstill buffer, current player/static-vehicle footprints, and conservative three-second crossing reservations. Authored path/group priority remains decisive before wait age. For equal-priority, uncommitted straight crossings, the vehicle approaching from the right receives a provisional preference until either actor has waited 3 seconds; then the existing turn/speed/arrival/wait tie-breakers resume. Other equal-priority movements use wait age for fairness. Closed, near-circular traffic loops are detected from their route geometry and receive maximum priority (256), overriding vehicle-group priority; approaching traffic does not inherit the priority merely because the roundabout lies ahead. This geometric heuristic and priority-preserving reservation policy are not a complete native OMSI right-of-way or signal model. Fixed-cycle SCO signal states are applied separately to linked route paths as described in the status table above. OBB sweeps in at most 0.05-second steps stop movement into occupied space, including during long frames; emergency blockage can require an immediate speed clamp. Vehicle dimensions come from configured bounding boxes; absent turning-radius data uses a class/wheelbase estimate. Polyline headings interpolate recovered tangents rather than jumping between tessellation chords. Routing backtracks from an infeasible later turn; if no drivable exit or loop exists, the entry route is rejected rather than inventing a disconnected end. Map load, queues, actual spawns, junction entry speeds, and unloads are logged.

[MapTrafficRuntimeProbe.cpp](../tests/MapTrafficRuntimeProbe.cpp) verifies connected-only entry selection, isolated/dead-end rejection, hidden/clear entry admission, camera-frustum/near-distance spawn gating (front, behind, beside, edge-straddling, near, and beyond-far-plane entries), immediate open-route retirement, complete ordered route containment in either direction, rejection of partial/out-of-order route overlaps, actual left/right junction traversal, exact-radius acceptance and impossible-radius rejection, a speed below 4.5 m/s on 10 m turns, acceleration/braking bounds, stopped-player-bus avoidance without mutating the bus, slower-leader following, close-queue restart, long-frame blockage, adjacent-lane clearance, crossing separation/progress, higher-priority precedence over an already-waiting lower-priority actor, route backtracking, forward loops, scheduled-departure clock rollover, non-duplicating departure partitioning, signal-cycle wrap/invalid-schedule handling, red/green/dark vehicle signal waiting, and authored pedestrian path offsets. [SceneryObjectConfigProbe.cpp](../tests/SceneryObjectConfigProbe.cpp) verifies signal phase parsing, path association, approach distance, zero-cycle fallback, and native-format stop/jump records. These are synthetic regressions, not proof of complete native driving parity. Cotterell startup checked 476 feasible endpoint routes across up to 16 seeds; 130 distinct spline IDs overlapped timetable paths, but the longest ordered contiguous match was 16 IDs, so no bus entry was accepted. A separate 220-second bounded run logged visible-end waits, off-screen endpoint unloads, and junction-path entries; it was stopped at the time limit rather than completing naturally, with no stderr recorded. This is log-based evidence, not visual driving validation. Resolving the Cotterell timetable/endpoint mismatch, native OMSI parity for conditional stop/jump timing and selected-time cycle origin, stop-line placement, sign compliance and authored right-of-way, fairness validation on representative live junctions, overtaking/lane changes, articulated swept-body dynamics, and physical collision response when the player drives into AI remain incomplete.

Implementation references: [MapConfigLoader.cpp](../src/map/MapConfigLoader.cpp), [MapRenderer.cpp](../src/render/map/MapRenderer.cpp), [MapRoadGeometry.cpp](../src/map/geometry/MapRoadGeometry.cpp), [MapSplineGeometry.cpp](../src/map/geometry/MapSplineGeometry.cpp), and [MapCollisionBuilder.cpp](../src/map/collision/MapCollisionBuilder.cpp). Regression coverage includes [MapConfigLoaderProbe.cpp](../tests/MapConfigLoaderProbe.cpp), [MapSplineGeometryProbe.cpp](../tests/MapSplineGeometryProbe.cpp), [MapRoadGeometryProbe.cpp](../tests/MapRoadGeometryProbe.cpp), and [MapSceneryPlacementProbe.cpp](../tests/MapSceneryPlacementProbe.cpp). See [OMSI2_MAP_FORMAT_REFERENCE.md](OMSI2_MAP_FORMAT_REFERENCE.md) for observed record layouts and the [configuration status index](CONFIGURATION_IMPLEMENTATION_STATUS.md) for the other file families.
