# OpenBus Completion TODO

This is the ordered plan for deciding when the current prototype is fully
implemented. A feature is only considered complete when its runtime path,
configuration behavior, and regression evidence all exist.

Release sequencing, priorities, parallel workstreams, and cycle gates are
tracked in [Docs/RELEASE_CYCLES.md](Docs/RELEASE_CYCLES.md); this checklist
remains the source of truth for feature completion.

## Status Legend

- `[x]` Implemented and validated in the current repository.
- `[~]` Runtime or parser work exists, but validation or edge-case coverage is
  still incomplete.
- `[ ]` Not implemented, or currently only parsed/consumed for compatibility.
- `[o]` Explicitly outside the currently supported scope.

## Contents

1. [Physics and wheel stability](#1-lock-down-physics-and-wheel-stability)
2. [Live wheel contract](#2-complete-the-live-wheel-contract)
3. [Material and texture behavior](#3-finish-material-and-texture-behavior)
4. [Dynamic displays and lighting](#4-implement-dynamic-displays-and-lighting)
5. [Vehicle/model configuration](#5-complete-vehiclemodel-configuration-coverage)
6. [Rendering and platform completeness](#6-rendering-and-platform-completeness)
7. [Final release gate](#7-final-release-gate)

## Lighting and weather development plan

The current weather path initializes precipitation, temperature, humidity and
an approximate, clock-driven sun altitude. Rain/snow use a bounded, depth-tested
GPU field in exterior/free-camera views; map/vehicle nightmaps and interior lights
have partial support. The following stages are incomplete and do not imply
verified OMSI parity:

- [~] Directional shadows now share depth conversion between cascade projection
  and receiver sampling for both supported NDC depth ranges, blend smoothly
  across cascade boundaries, cull casters per cascade, and reuse submission
  state during incremental refresh. Low/Medium/High presets select 1024/2048/
  4096 texels per cascade; refresh work is bounded per frame. Camera,
  preference, scene-lighting and map-scenery probes pass. The camera probe also
  verifies all split-frustum corners remain inside each cascade for vertical,
  horizontal, and oblique sun directions, four supported shadow resolutions,
  and both device NDC depth conventions. It also checks rejection of singular
  or non-finite views, non-finite projections/camera parameters/sun directions,
  degenerate projection scales, unsupported resolutions/depth conventions,
  and non-finite cascade-blend inputs. The benchmark optionally collects
  per-frame Diligent duration queries in a separate pass with
  `OPENBUS_BENCHMARK_GPU_TIMING=1`; device support is reported explicitly, and
  query completion waits occur outside CPU frame-time measurements. A
  Berlin-Spandau/MAN_DL05 run at 1280x720, Medium shadows and VSync off collected
  40 GPU samples per phase in one run with shadows on and one with them off.
  Median GPU milliseconds (on/off) were baseline 1.93/1.80, camera cycle
  2.88/2.61, third-person zoom 7.17/7.24, driving controls 7.16/7.20, and
  dashboard interaction 3.34/3.14. These single-run differences are small
  relative to observed tail variability (camera-cycle p95 was about 11.1 ms in
  both runs), so they do not establish a reliable shadow GPU cost or benefit.
  Dense-scene visual transitions and native parity remain unverified. A
  controlled
  Berlin-Spandau/MAN_DL05 benchmark used 360 measured frames per phase, medium
  2048-shadow quality, and VSync off, with two runs each for shadows on/off.
  The on-minus-off phase median deltas ranged from -0.07 to +0.53 ms, comparable
  to same-setting run variation; this benchmark measures host wall-clock frame
  time rather than GPU timestamp execution, so it does not establish shadow GPU
  cost. Paired Berlin-Spandau captures with shadows on/off were mostly
  byte-identical; the largest changed-pixel fraction was 0.0531% in the front
  view and differences were localized. This does not demonstrate a clear
  dense-scene shadow transition or native parity.
- [~] Establish a validated shared weather snapshot with explicit units and
  optional unknown observations. Precipitation, temperature and absolute
  humidity are published to the existing system variables; the additional
  observations are retained; visibility drives approximate GPU distance fog,
  optional manual brightness drives surface lighting and nightmaps, and the
  optional cloud style, base and wind drive a procedural GPU layer. Other
  observations are not yet consumed by the renderer or physics. Runtime weather
  can be edited in the pause menu. Numeric weather values blend over 30 seconds
  of simulation time when changed through the pause menu, control API, or METAR
  refresh; precipitation/cloud types and retained preset metadata switch at
  completion, while optional observations blend only when both states provide
  values. `OpenBusWeatherTransitionProbe` covers midpoint interpolation,
  shortest-path wind direction, unknown optional observations, retargeting,
  immediate assignment, invalid inputs, and deferred/cancelled preset surface
  seeding. An earlier 167-case CTest run had one environment-dependent skip.
  The transition probe also checks that previously
  unknown observations and precipitation type remain unchanged until the
  30-second boundary, including zero elapsed time. A Berlin-Spandau/MAN DL05
  replay waited over 31 simulation seconds per weather request and captured
  clear, fog, rain, and snow by day and night. All eight manifests report the
  requested weather and no runtime error; inspected views show fog, rain, snow,
  and a day/night lighting difference. Reflection-specific capture, cabin
  behavior, accumulation, and native visual parity remain open. Details:
  `captures/OB-C3-WEATHER-TRANSITION-20261216/runtime-report.md`.
  Per-vehicle exposure remains incomplete.
- [~] Add user-defined weather configuration and a METAR adapter. Specify
  station selection, report age, refresh, timeouts, offline behavior, units,
  missing/variable observations and error reporting; test parsing independently
  of the network. Do not equate METAR cloud cover codes with OMSI cloud types
  without a documented mapping. An offline METAR observation parser now retains
  missing and bounded observations, cloud layers, altimeter settings, weather
  groups and unparsed tokens; bounded dew-point, absolute-humidity and
  relative-humidity conversions are tested and exposed in the custom editor.
  These approximations are not validated against OMSI. Altimeter settings are
  not station pressure.
  `OPENBUS_METAR_STATION` fetches NOAA station reports at startup with bounded
  requests and freshness checks, applying supported observations with explicit
  precipitation approximations and rejecting incomplete or unsupported reports.
  The pause menu can apply installed `.owt` presets, fetch a worldwide station
  asynchronously from the bundled CSV catalogue or a directly entered ICAO code,
  or apply a validated custom configuration, with explicit failure and
  stale-request handling. Active METAR stations refresh every ten minutes of real
  time, retaining current weather on failures and retrying. Several `.owt`
  conversions are approximations; some accumulation fields remain unapplied.
  The station picker uses NOAA's directory modification times to show stations
  updated within the last hour, with background refresh and explicit fallback;
  actual report freshness and supported observations are checked on fetch.
  Preset fog height, optional precipitation parameters, ground-wetness values
  and presence-only snow flags are retained in the weather snapshot so later
  rendering and surface physics can consume them without reloading the file.
  Native analysis: `FUN_00753658` reads the preset temperature pair and the
  same offsets are populated from the METAR temperature/dew-point group in
  `FUN_0063cef0`. `FUN_007d2500` normalizes the precipitation byte by 255
  before a separate squared use. `FUN_007e0368` reads the first ground-wet
  value divided by 79 and the third by 255 for certain surface flags; its
  surface-update path also uses the second and third values under additional
  surface-flag and temperature conditions. OpenBus currently maps only the
  first value to classified-road water; the remaining effects are not
  equivalent to its water/snow/ice model and remain retained but unapplied.
  `OpenBusWeatherPresetProbe` and `OpenBusPhysicsContactProbe` pass for the
  implemented approximation; they do not establish parity for the other fields.
  Keep the additional ground-wetness effects blocked until a documented surface
  mapping or controlled reference establishes their effect on water, snow, ice,
  or friction. Keep preset fog height blocked until its units and rendered
  effect are established; do not map it to a world-space layer by assumption.
  `FUN_006ff0fc` publishes the preset precipitation type unchanged and the
  intensity byte divided by 255 to the native script variables; OpenBus now
  uses the same 0/1/2 clear/rain/snow convention rather than its earlier 1/2/3.
  This includes preserving nonzero intensity for clear presets. `FUN_00753224`
  limits visibility to 100000/intensity for rain and 20000/intensity for snow
  when intensity is nonzero; rendering applies these limits, using a continuous
  0–255 intensity for non-preset sources.
  `FUN_0063cef0` stores the numeric part of METAR Q pressure directly in the
  same field loaded by `[press]`, supporting hectopascal units. OpenBus stores
  that value but does not yet model pressure effects.
  The preset fog-height value feeds a cloud/fog color blend with snow-specific
  handling. The traced path does not establish a conversion to an actual
  vertical layer or enough inputs to reproduce its lighting behavior, so OpenBus
  keeps the value unapplied rather than treating it as a world-space height.
  NOAA station reports now cache only after parser, freshness, and supported-
  observation validation. On network failure, a cached report is revalidated
  against the existing two-hour age and five-minute future-skew bounds before
  use; stale or malformed cache entries are rejected. Cache-write failures are
  logged without blocking valid online weather. The cache uses the platform
  user cache directory and accepts `OPENBUS_METAR_CACHE_DIR` as an override.
  `OpenBusMetarNoaaCacheProbe` covers validated online caching, fresh offline
  fallback, stale rejection, malformed-response non-caching, and cache-write
  failure. Automatic station selection, cloud-type mapping, and broader
  precipitation support remain open.
- [~] Compute sun direction and altitude from the simulation date/time and
  map geographic coordinates; determine the supported coordinate/time-zone
  source and keep an explicit manual override. Feed the same lighting state
  to vehicle, scenery and terrain passes and their reflections, with
  daylight/twilight/night and nightmap transition tests. An approximate
  local-solar-time model now updates sun direction, altitude, daylight and
  vehicle/scenery nightmaps, with configurable latitude and a manual altitude
  override. Daylight ambient fill now rises to 0.68 while directional diffuse
  falls to 0.32, preserving their combined light budget and reducing shadow
  contrast; focused probes cover twilight ordering and a Berlin winter 10:19
  sun angle. Native captures also succeeded on Berlin-Spandau (1994) and
  Cotterell (2016) at 10:19 in clear winter daylight; both reported ready
  renderer state and no runtime error. Visual before/after comparison and
  time-lapse validation remain open because low sun still produces long
  shadows. Map-derived coordinates, time zones and native parity remain open.
- [~] Implement GPU-driven sky, cloud layers, fog and precipitation using
  visibility, cloud base/type, wind and precipitation intensity. Preserve
  alpha, depth, camera, reflection and indoor behavior; use bounded particle
  resources and avoid per-frame CPU vertex generation. Add image-based GPU
  tests, representative captures and CPU/GPU timing. Model and multi-material
  shaders now support visibility-based distance fog, with a fixed background
  color and fogged reflection views. An opt-in procedural cloud plane uses
  camera orientation, approximate base height, wind, brightness and visibility
  in main and reflection views; GPU image probes cover its basic behavior.
  GPU rain and snow now use a bounded periodic world-space field, wind and
  scene-depth occlusion in exterior/free-camera views.   A user-configurable approximate GPU fog layer now integrates ray distance
  below a height above the player's local ground, including surfaces, clouds and
  precipitation; its mapping to preset fog height is unresolved.
  Native OMSI cloud and
  precipitation assets, multiple or volumetric layers, sky illumination,
  sheltered/interior and mirror precipitation,
  representative captures and timings remain open.
- [~] Define weather accumulation, drying, freezing and thawing over time;
  connect texture surface classifications to wheel contact friction and water/
  ice effects, without reducing grip merely because air temperature is low.
  Spline-road texture classifications now reach individual wheel contacts;
  global water and snow accumulation, drying, melt, preset wetness, gradual
  freezing/thawing and authored snow/slush reduce grip approximately. Dry cold and
  unclassified contacts keep existing grip. Deterministic accumulation,
  dry/wet/ice braking and dry/ice steering are covered. Moisture-enabled spline
  textures have approximate water-dependent GPU darkening and specular highlights;
  classified spline textures blend toward snow color with accumulated snow.
  Terrain base and blended texture layers also receive approximate GPU snow
  shading, and ground snow reduces wheel grip on terrain; `[snow]` and
  `[snowOnRoad]` seed terrain and road separately.
  The pause menu can independently clear accumulated road water, road snow, or
  road and ground snow without changing the current weather.
  Framebuffer probes cover dry, wet, partial snow, full snow and layered terrain
  on both culling backends. Spatial accumulation,
  physical ice depth, shelter, terrain/scenery classification, puddle reflections,
  scenery snow visuals, wet/icy terrain classification and native tire-force
  parity remain open.
- [~] Model window wetness and wiper clearing for `Rain_Window_Norm_Wetness`
  and related script variables. Both script backends run authored wetness and
  wiper logic independently per vehicle, including zero-timegap behavior.
  Vehicles without authored scripts now use a separate per-vehicle fallback
  for bounded front/normal/wiped wetness, three wiper modes, intermittent
  timing, washer input and animated wiper variables. The fallback follows the
  `OpenBusScriptInputRuntimeProbe` verifies wetness bounds, clearing modes,
  zero-timegap stability, and authored-script precedence on native OSC and Lua;
  non-finite starting wetness is sanitized before clamping. The fallback follows the
  installed MAN DL05 rain/wiper script's distinction between the normal and
  wiped wetness layers; it is not claimed as universal native behavior.
  `OpenBusScriptInputRuntimeProbe` verifies scriptless accumulation, wiper
  clearing, mode limits, intermittent timing, washer input, zero-timegap
  stability, and preservation of authored script behavior on both backends.
  Rain-versus-snow parity, sheltered/indoor exposure, wind, vehicle motion,
  washer visuals and representative visual verification remain open.
- [~] Implement per-vehicle cabin thermal state with ambient exchange, heating/
  ventilation inputs, doors/windows and passenger contribution, using authored
  scripts where they already supply behavior. Both script backends can run
  authored cabin updates with ambient initialization, bus isolation and
  zero-timegap behavior. Vehicles without authored scripts now initialize a
  cabin temperature from ambient weather and exchange toward ambient with a
  bounded 30-minute fallback time constant. `OpenBusScriptInputRuntimeProbe`
  verifies two-vehicle isolation, ambient convergence, authored-script
  precedence without fallback double-application, and finite, unchanged
  temperatures over 64 repeated zero-timegap updates. This is an OpenBus approximation,
  not a universal OMSI rate; it deliberately omits HVAC, doors/windows,
  passengers and cabin humidity. Authored scripts retain precedence. Detailed
  thermal inputs and representative visual verification remain open; avoid
  double-applying heat.
- [~] Validate the combined system on real maps and buses across clear, fog,
  rain, snow, ice, day/night and cabin heating. Record unsupported controls,
  missing data and native OMSI comparisons separately from local regressions.
  A native HTTP smoke capture now covers BRT Berlin with
  `MB_C2_EN_BVG/MB_C2_E6_Gn_4T_main.bus` at noon in clear weather
  (`capture_ready=true`, capture job succeeded). A further native HTTP run
  loaded BRT Berlin with `MAN_DL05/MAN_DL05.bus` and captured clear, fog, rain
  and snow at noon and 23:00 (eight successful capture jobs, six PNGs plus a
  state manifest each). The manifests recorded the requested weather values,
  `capture_ready=true`, and no runtime error; representative daytime and
  nighttime images were inspected. The run exercises one map/bus pair only and
  does not validate accumulated ice, cabin heating, or OMSI parity; additional
  map/vehicle pairs and those remaining checks are still open.
  A later Berlin-Spandau/MAN DL05 matrix also produced eight successful
  day/night capture jobs and 48 PNGs with no runtime error, but API/manifests
  reported precipitation type 0 for every requested condition; visibility,
  brightness, cloud, fog-top and wind values were null, while precipitation
  rate and temperature drifted. The standard view set had no reflection-
  specific camera. This latest run is inconclusive for weather separation,
  nightmap transitions, and cabin behavior. Details:
  `captures/OB-C3-WEATHER-CAPTURE-MATRIX-20261216T0128Z/runtime-report.md`.
  A native HTTP capture also loaded Bad Karlstein with
  `Vehicles/MAN_DL05/MAN_DL05.bus`; the state had 20 passenger routes, two
  traffic vehicles, 208 waiting passengers, no selected HOF, and no timetable
  entries. A separate capture loaded `BotW 2.9` with
  `Vehicles/Dennis_Enviro400/E400_NWFB_fictional.bus` and
  `Vehicles/Dennis_Enviro400/BoTW.hof`; the API reported ready and
  `capture_ready=true`, but zero timetable lines/courses/trips. These are
  rendering/startup checks, not timetable validation. The E400 audit reports
  the bus as valid but still warns that passenger-cabin
  `[ticket_sale_money_point]` and `[ticket_sale_change_point]` are unhandled
  and that `[viewpont]` is unknown in its model CFG; their intended semantics
  are recorded in `Docs/INSTALLED_ASSET_SEMANTICS_UNVERIFIED.md`.
  Bad Kinzau 3 also reached ready with MAN DL05 (37 passenger routes, 30
  traffic vehicles, 460 waiting passengers) and completed a standard-view
  capture. A further native HTTP run loaded Grundorf with MAN DL05; it reported
  three passenger routes, 81 traffic vehicles in the capture manifest, and 52
  waiting passengers, then produced all six standard-view PNGs with an empty
  runtime error. Timetable line/course/trip counts were zero, so it was a
  rendering/startup check only. In contrast, HTTP scenario attempts for
  Baumgarten and Berlin-Gatow und Kladow did not reach ready within bounded
  waits: both jobs
  remained running while the API stayed at the menu with no selected map.
  Baumgarten's runtime log reached scene loading for 111 tiles before
  progress stopped; Berlin-Gatow emitted configuration diagnostics but no
  ready state or capture. These maps remain blocked, not validated.
  A native-backend HTTP capture also covers Cotterell with
  `MAN_DL05/MAN_DL05.bus` (`capture_ready=true`); that map reports zero
  timetable lines/courses/trips and two itinerary-inaccurate AI prefix
  fallbacks. Those zero catalog counts predate explicit HOF selection in the
  HTTP API and do not establish map/HOF incompatibility. The API now accepts a
  root-relative `hof_configuration`, reports the selected HOF in state, and
  refreshes the catalog before publishing its counts.
  A subsequent Cotterell capture completed with five traffic vehicles and 196
  waiting passengers and saved the standard exterior views plus driver view 7.
  It again had no selected HOF, so timetable eligibility was not exercised.
  The left view is obstructed by a nearby tree and the dashboard image is dark;
  without a controlled camera/weather comparison these remain visual
  observations, not confirmed defects. Logs also reported missing `Kennz.bmp`
  textures for AI vehicles and one dropped 0.1167-second simulation interval
  during capture; neither is attributed to the rendered player bus.
  A native HTTP capture also covers Berlin-Spandau with
  `MAN_DL05/MAN_DL05.bus`, `Vehicles/MAN_DL05/Spandau 94.hof`, and calendar
  year 1994 (matching the raw `[years]` metadata endpoint). The API reported
  `ready`, `capture_ready=true`, an empty `last_error`, 129 passenger routes,
  and 4 timetable lines / 6 courses / 1,037 trips; the capture completed with
  the standard views, driver view 7, and manifest. Logs confirmed native OSC
  for 25 scripts and loaded 71 HOF routes / 172 stops. The catalog matched 36
  map routes, with 84 having no matching sequence, 1 ambiguous, and 8 too
  short; stop-pose matching also reported 62 missing stops on 25 routes,
  including 14 routes with no located stops. A focused controller regression
  confirms a trip remains selectable from the HOF-matched catalog when an AI
  route is absent and one stop pose is missing; player eligibility does not
  depend on AI route registration or complete stop geometry. Timetable service
  is therefore
  only partially validated, and this single pair does not close map or vehicle
  coverage. A current-branch API replay of the same installed pair on
  1994-06-15 again reached running with `capture_ready=true`, an empty
  `last_error`, 129 passenger routes, and 4 lines / 6 courses / 1,037 trips;
  AI traffic was explicitly disabled for this catalog check. This confirms
  repeatability for this one pair, not broader timetable coverage.
  A same-map capture attempt then ran the MAN DL05 and E400 on Berlin-Spandau,
  using the same Spandau 94 HOF, 1994-06-15 at noon, default clear weather, and
  disabled AI populations. Both scenarios reached ready with `capture_ready`
  and empty `last_error`; each reported 129 passenger routes and 4 lines / 6
  courses / 1,037 trips, and each produced the standard views plus driver view
  7. The initial E400 run advanced one second during setup, and some side views
  were dominated by close scenery. A repeat at `Betriebshof Spandau` paused
  each simulation and reset the clock before capture; both manifests record
  1994-06-15 at 12:00:00 with `paused=true`. Parked depot buses still obscure
  the side views, and the MAN dashboard is much darker than the E400 view.
  Without an OMSI baseline these are unresolved visual observations, not
  confirmed defects, and the pair does not close the screenshot release gate.
  Session evidence (manifests, PNGs, and logs) is in
  `files/same-map-bus-comparison` and
  `files/same-map-bus-depot-comparison`.
  Capture provenance: source HEAD `27ae50efce41cd16edf8c609c2e042308b0116cc`
  (dirty worktree); `OpenBus.exe` SHA-256
  `30B849AA4018C3D24A624AE95AB3557C2289F249D807729FAF4D2AE19D711B`;
  OMSI Steam build `26942573`. SHA-256 of selected inputs:
  Berlin-Spandau `global.cfg`
  `785FB4472EC6FB3D574750606814B1C548BC0517233F0E4EE89D9551E6ADC8FE`,
  MAN DL05 `.bus`
  `D3BC386D3AD77FA4764E6D2ADF04E0F177E0A3DD3B0705488D6E3503226A486C`,
  E400 `.bus`
  `F29B9A8EF1EA441F807DBEF8324C050A7823055B3A89550A1E8BA0EE3AF5DE73`,
  and Spandau 94 `.hof`
  `3DA477189B015DC2A48DD9377932F9DFCC252C329C507A7657CAEDA668B20A30`.
  These hashes pin the scenario/config inputs, not the complete transitive
  scenery and texture asset closure.

## 1. Lock down physics and wheel stability

- [~] High-speed bump stability: local-axis damping, softened contact response,
  and steering-rate damping are implemented. A deterministic stress probe now
  exercises bump traversal, steering reversals during the high-speed bump,
  braking, and fast wheel contact with two- and three-axle configurations.
  Each layout reverses steering six times during the bump window at 12.3 m/s or
  faster while remaining within the existing finite-pose, angular-speed,
  suspension-travel, wheel-pivot, and braking bounds; broader solver/contact
  tuning remains. Single-bus updates also reject non-finite elapsed time
  before fixed-step accumulation; `OpenBusStabilityProbe` covers NaN and
  positive infinity followed by a valid advancing update.
- [~] The wheel/static contact defaults use the more compliant settings, and
  the deterministic stress probe passes for both axle configurations (maximum
  chassis angular speed 0.275 rad/s; suspension travel 0.208 m or less). The
  probe repeats each axle scenario and checks that all reported metrics match
  within 1e-9. Further solver tuning is blocked on a validated
  vehicle/reference envelope; the probe alone does not establish native OMSI
  parity. Do not accept visual smoothness alone as proof of stability.
- [~] Articulated flags, coupling points, and front-coupling character data are
  carried into the physics configuration; rear-section placement aligns
  authored anchors, and the physics API can advance two sections through
  synchronized fixed-step accumulation and per-section collision dispatch in
  one shared world step. Type 1 bus coupling uses a universal joint with
  authored alpha/beta stops and is integrated into player-bus spawn, physics,
  rendering, and teardown. Type-0 numeric character records, including
  descending beta endpoints, are retained with an unsupported warning;
  type-0 truck physics, native axis parity, and coupling sounds remain
  incomplete.

Done when the physics probe is repeatable and reports numerical bounds, and
both supported vehicles pass it without wheel shake or explosive motion.

## 2. Complete the live wheel contract

- [~] ODE wheel translation and orientation were corrected and smoke-tested.
  Static default/ODE app captures of MAN DL05 and Studio Polygon 400MMC show no
  obvious wheel-to-arch mismatch. `OpenBusCameraMathProbe` now asserts that the
  ODE wheel-render transform places each mesh center on its wheel mount under
  four chassis orientations; authored tire-to-arch clearance remains
  asset-specific and unverified.
- [~] Deterministic two-/three-axle pose bounds cover dynamic wheel placement,
  and the stress probe now checks dynamic simulated wheel poses through the
  render transform for both axle layouts. Static default/ODE captures run from
  isolated working directories, and `OPENBUS_CAPTURE_DIR` can direct captures
  to distinct output directories. The stress probe reports generic wheel-pivot
  errors of 0.0812602 m (two-axle) and 0.150432 m (three-axle), with near-zero
  render-center error; it does not measure tire/arch clearance. A controlled
  telemetry replay reached `capture_ready` for MAN DL05 and Studio Polygon
  E400 in both default and ODE modes. Its bounded steering/throttle commands
  returned successful jobs, but all four cases remained at 0 m/s, 0 m
  displacement, and zero suspension travel. Wheel-body pose did not change
  under steering; that matrix excludes the separate steering/rolling angles,
  which are now exposed by the opt-in loopback snapshot. A follow-up diagnostic
  found `physics_frozen=true` despite render-loop `paused=false` during an
  in-bus startup. Normal initial startup froze the simulation even when
  `spawnInBus=true`; the articulated rear shared that incorrect freeze policy.
  The initial front/rear freeze decision now follows
  `!benchmarkMode && !startupSelection.spawnInBus`. The API publishes fixed
  `physics_frozen` and `steering_target_angle_radians` fields. The post-fix
  replay verified an unfrozen simulation and responsive steering target/front
  wheel angles for MAN DL05 and Studio Polygon E400 in default and ODE modes:
  about ±0.3013 rad for MAN DL05 and ±0.4293 rad for E400, returning to center.
  Inputs were steering-only with zero throttle/brake. Measured peak speeds of
  0.0085–0.0139 m/s were passive settling, not a deliberate motion test. No
  safe bump target was identified, so no motion or bump traversal was
  attempted. A read-only review of the available map/runtime evidence could
  not establish a safe reproducible route or named bump target. Motion and bump
  checks are blocked pending an evidence-backed route and target with a
  permitted speed boundary. Stationary and steering response are evidenced; motion, bump,
  visual parity, and tire/arch clearance remain unverified.
  A passive Berlin-Spandau/MAN DL05 startup smoke later reached
  `capture_ready=true` with `physics_frozen=false`, `paused=false`, and no
  runtime error; it sent no controls and does not verify motion. Evidence:
  `captures/OB-P1-PASSIVE-SMOKE-20261215T015845Z/runtime-report.md`.
  Evidence: `captures/OB-C1-WHEEL-LIVE-POSE-20261214T231051Z-b8b51e50/`,
  `captures/OB-C1-WHEEL-LIVE-POSE-20261214T234731Z-angle-replay/`,
  `captures/OB-C1-WHEEL-LIVE-POSE-20261215T000531Z-physics-frozen-check/`,
  `captures/OB-C1-WHEEL-LIVE-POSE-20261215T000850Z-unfrozen-validation/`.

Done when MAN DL05 and E400 wheel poses pass stationary, steering, bump, and
motion checks in both supported rendering modes.

## 3. Finish material and texture behavior

- [~] Environment maps are wired through texture loading and a reflection
  shader; a GPU probe verifies opposite reflection directions and zero,
  partial, and full opacity with a generated map. Representative assets and
  in-game visual parity remain.
- [~] `[matl_envmap_mask]` textures are parsed, asset-validated, and carried
  through vehicle and scenery uploads; their alpha scales environment
  reflections, with diffuse alpha used when no mask is authored. Parser,
  asset-validation, and installed-root audit checks pass. A native HTTP
  scenario with the mask-using Citaro on BRT Berlin reached `capture_ready` and
  completed six views; BotW reached the same state and logged an active scenery
  mask. Generated GPU assertions now verify zero- and half-alpha environment
  masks and diffuse-alpha fallback; both `OpenBusDiligentVulkanProbe` and
  `OpenBusDiligentVehicleRenderProbe` pass. Native visual parity remains
  unverified.
- [~] Transparent batches sort back-to-front with render type as a tie-breaker,
  and transmap triangles sort back-to-front within each batch. Probes cover
  overlapping alpha/no-Z-write behavior, both ordering rules, and separate
  reflection triangle accounting. A generated two-layer case checks sorted
  alpha blending in the reflection framebuffer; asset-level glass/decal
  overlaps and in-game mirror parity remain to validate.
- [~] Bump-map rendering now has GPU regression coverage for generated-map
  opposite-direction shading, zero strength, and strength clamping.
  Representative OMSI visual parity and parallax semantics still need
  validation.
- [~] Parser-built material states verify `matl_change` item selection, and a
  focused runtime-helper probe covers case-insensitive CTC replacement and
  texture-array layer clamping. A generated hidden-GL vehicle fixture switches
  item-specific lightmaps through two controller values, verifies distinct
  decoded/uploaded textures and restoration of the base material.
  Native independent primary-texture replacement semantics and representative
  MAN DL05/E400 asset parity remain unverified.
- [~] A GPU regression verifies that a missing auxiliary transmap binds
  texture zero after a prior material used a transmap. An asset-request probe
  covers delayed decode completion, terminal decode failure, and a later valid
  request. A hidden-GL vehicle probe injects DXT5 upload failure and verifies
  the decoded fallback renders after retrying the same cache entry.
- [~] Automated probes cover PNG RGBA, 32-bit alpha TGA, indexed/RLE TGA,
  DXT1/DXT4/DXT5 DDS, transmap alpha, lightmap, and free-texture rendering.
  JPEG decoding is covered by a compact grayscale fixture. BMP decoding now
  covers 16-bit BI_RGB 5-5-5 and BI_BITFIELDS RGB565, including rejection of
  overlapping masks. All five texture address modes are checked from CFG
  parsing through GL enum mapping.
  Inline SCO address directives are recognized by both scenery and model
  loaders; GPU coverage verifies border sampling on both axes and wrap-state
  changes on a shared texture. Representative scenery parity remains unverified.
  A GPU material probe verifies nightmap overlays, black-texel neutrality, and
  zero-strength behavior, plus directional environment-map sampling and blend
  opacity with a generated map.
- [~] Scenery material UV translation uses per-placement script variables for
  both axes. Generated rendering coverage exercises independent placements;
  representative OMSI visual parity remains unverified.
- [~] Scenery `[matl_lightmap]` and `[alphascale]` apply per-placement
  controllers. Base and selected item lightmaps have generated rendering
  coverage for interpolation, missing textures, and clamping. Other material
  item modifiers and native visual parity remain unverified.
- [~] Scenery `[matl_bumpmap]` uses the vehicle normal-map shader, with
  generated coverage for strength, map directions, and unavailable textures.
  Native bump/parallax behavior and representative visual parity remain
  unverified.
- [~] Scenery `[matl_envmap]` applies alpha-aware spherical reflections using
  the vehicle opacity factor. Generated coverage exercises both culling paths,
  strength clamping, and unavailable textures; dynamic material items and
  native visual parity remain unverified.
- [~] Scenery `[matl_nightmap]` supports base and script-selected item maps,
  with generated coverage for independent placements, visibility gates, and
  missing textures. SCO `[NightMapMode]` modes 0-4 now follow weather,
  continuous lighting, or authored suppression hours; image-adjacent
  texture-CFG schedules override the object schedule. Native timing variation
  remains unsupported, as do item modifiers other than nightmaps and
  lightmaps. Native visual parity remains unverified.

Done when every supported material keyword has a documented runtime semantic,
representative assets exercise it, and screenshots/logs or focused tests prove
it.

## 4. Implement dynamic displays and lighting

- [~] Implemented the basic `[illumination_interior]`/`[interiorlight]`
  runtime path: assigned mesh groups receive controller-driven point-light
  shading. A vehicle-level probe verifies live controller updates and reset;
  GPU coverage checks color isolation, zero strength, and distance attenuation.
  `[light_enh]` now renders a camera-facing, alpha-masked bloom with authored
  color/size, controller multiplier, sunlight attenuation, and exponential
  time-constant smoothing. A hidden-GL vehicle probe verifies mask-channel
  handling and controller timing. `[light_enh_2]` renders directional and
  omnidirectional billboards with camera alignment modes and cone-angle
  brightness. A hidden-GL probe verifies authored color/mask and cone rejection.
  Vehicle `[spotlight]` records now provide approximate, script-selected beams.
  Scenery `[maplight]` records now illuminate map geometry with a bounded
  per-view point-light pass. Scenery `[light_enh_2]` directional, omnidirectional,
  and approximate rotating effects now use controller-driven transparent meshes;
  authored light bitmaps are supported, with a generated radial texture for the
  standard effect. Camera-aligned rotation and cone/fog intensity behavior remain
  incomplete. Starburst/fog/effect-only behavior, fog scattering, spotlight shadows
  and attenuation, and OMSI intensity/sunlight parity remain incomplete.
- [~] The installed E400 binds text-texture slot 3 to `cockpit_temperatur`,
  which `cockpit.osc` writes from `Cabinair_Temp`; its `[interiorlight]`
  records use named controllers such as `lights_beleuchtung_oberdeck` and
  `lights_beleuchtung_unterdeck`, which `lights.osc` sets from electrical and
  panel-switch state. A format-driven integration probe verifies a configured
  display slot updates from initialization and frame-script string values
  without replacing its texture manually. The vehicle draw-material probe
  verifies that a named interior-light controller changes brightness and
  clears stale draw state when switched off. Parser and GPU probes cover the
  related configuration and lighting paths, but an integrated E400 runtime
  comparison and OMSI baseline capture are still needed; the installed assets
  alone do not establish image parity.
- [~] In-game lighting flicker has been reported, but the bundled fixtures do
  not reproduce it and the affected light source (interior, nightmap, exterior,
  or scenery) is not identified. The installed E400's named interior-light
  variables are set from electrical and panel-switch state in `lights.osc`,
  but that does not tie the report to this bus or source. No controlled OMSI
  flicker capture is available, so changing light-controller timing or shader
  behavior would be speculative.

Done when a configured display changes from script input and interior lights
change from their controlling variables without manual texture replacement.

### E400 OMSI/OpenBus comparison gaps

- [~] Implement rendering semantics for retained `[VFDmaxmin]` display limits
  and `[tex_detail_factor]`. Positive finite detail factors now reach Diligent
  vehicle materials and map to mip LOD bias with `log2(factor)`, so factors
  below one favor finer mips and factors above one favor coarser mips. This is
  an OpenBus approximation, not verified OMSI texture-switch behavior; the
  non-Diligent path and native image parity remain unverified. A focused Vulkan
  render probe samples an explicit seven-level mip chain at negative and
  positive bias and verifies that the expected levels are selected; it passes
  on the local device and skips when Vulkan or a hidden window is unavailable.
  The installed
  E400 model labels `[VFDmaxmin]` as a visibility bounding box, but its
  coordinate ordering and view-context behavior remain unverified. Compare
  dashboard LCD, odometer and center-display captures before claiming parity.
  A BotW 2.9 / E400_NWFB_fictional runtime smoke reached `capture_ready` and
  completed the standard-view capture with no reported runtime error; the
  installed model uses factor 1.0, so this validates renderer startup and not
  the non-neutral mip-bias behavior or OMSI parity.
- [~] Startup appearance selection now applies CTI slot replacements through
  model `[CTCTexture]` entries to the mesh's base texture names; the bus
  `[friendlyname]` default paint uses its matching CTI item when present. CTI
  `[setvar]` overrides are applied before script initialization, covering
  repaint-specific visibility variables. CTI discovery is scoped to the
  texture directories declared by model `[CTC]` templates when matching CTIs
  are found; otherwise it retains broad discovery for compatibility. Template
  index semantics and E400 dashboard/body variant parity remain unverified.
  The installed E400 has one `[CTC]` template with index 0 pointing to
  `Texture\Advert` and three CTI paints there. This confirms the scoped-folder
  path but provides no evidence for multiple templates or nonzero indices; no
  running Ghidra instance or decompilation documentation covers that behavior.
- [~] Basic `[illumination_interior]`/`[interiorlight]` emission is active
  for assigned meshes, `[light_enh_2]` renders a base bloom, and `[spotlight]`
  provides approximate beams. The installed E400 assets now exercise the
  named-controller path in a focused material probe; integrated E400 render
  comparison and dashboard-lighting parity still require an OMSI baseline.
- [~] Complete `[matl_bumpmap]` and `[matl_envmap]` semantics, including
  strength and lighting interaction, then compare the dashboard binnacle and
  cab surfaces again. Basic shader paths and generated probes exist.
- [~] Complete `[texttexture]`/`[texttexture_enh]` compatibility with authored
  OMSI fonts, layout, and display-background/alpha semantics. Horizontal
  alignments 0–5 and grid spacing are implemented. Text textures now refresh
  when their source string changes, even when a bus script omits
  `Refresh_Strings`; explicit refresh requests remain supported. Vehicle
  `[matl_transmap]` references using `\S:n` now bind the corresponding script
  texture through runtime material overrides. The focused probe covers slot
  selection and draw-override propagation. A controlled MAN DL05 runtime
  attempt loaded Berlin-Spandau with `Spandau 94.hof`, applied the fixed
  engine-key press/release, and changed simulation time from 12:10 to 12:11
  without a restart. Both API captures were ready with no runtime
  `last_error`, but the dashboard readout remained blank in both frames. The
  API now derives a nullable boolean from the fixed `elec_busbar_main` variable
  when present and finite; it does not expose arbitrary script-variable access.
  A build-review runtime replay reported `false` before and after the engine-key
  action and clock change, so the bus remained unpowered and the display was
  not evaluated. A cockpit-key drag retry also stayed `false`; its logged
  screen target exceeds the captured 1936×1119 window image and may not have
  reached the key. A later coordinate-verified retry used client point
  `(960,919)`, insertion drag `(-20,0)`, and first-detent drag `(0,-90)`, but
  the   field remained false throughout. No further controls or clock change were
  sent. User-authorized fixed engine-key press and press/release attempts both
  left `main_display_powered=false`. A narrowly scoped fixed control now invokes
  only the installed `cp_batterietrennschalter_toggle` event. In the approved
  refresh run it changed the fixed power gate to true, and captures show the
  dashboard change from a blank green screen at 12:10 to the “Willkommen bei
  MAN” splash after the one-minute clock update, with no application restart.
  Both manifests report powered, capture-ready state and no runtime error.
  This verifies an in-place display update, not time-specific content,
  alignment, font, background/alpha, or broader visual parity. Evidence:
  `captures/OB-C3-MAN-DL05-DISPLAY-REFRESH-20261216T0105Z/runtime-report.md`,
  `captures/OB-C3-MAN-DL05-KEY-TOGGLE-20261216T0055Z/runtime-report.md`,
  `captures/display-power-20261215-194726/runtime-report.md`,
  `captures/display-power-check-20261215-195348278/runtime-report.md`, and prior
  runtime records:
  `captures/OB-C3-MAN-DL05-DISPLAY-CAPTURE-20261214T224222Z-76497f13/` (API
  transcript, before/after dashboard frames and manifests),
  `captures/OB-C3-MAN-DL05-DISPLAY-POWER-20261214T232427Z-76bf041d/`,
  `captures/OB-C3-MAN-DL05-COCKPIT-KEY-20261214T232759Z-96062482/`, and
  `captures/OB-C3-MAN-DL05-COORD-RETRY-20261214T233606Z-1516588e/`. Fallback
  rasterization and remaining format details still differ.
- [x] Pair the selected number-list entry with `[registration_list]`, expose
  the plate as `ident`, and rasterize its text texture on initialization; the
  default E400 plate was visible in the real-model capture.
- [~] Validate registration selection against installed vehicle files, complete
  full OMSI selection UI parity, and verify odometer behavior against the
  reference capture. Selection and odometer state persist.
- [~] OpenBus capture mode now saves E400 driver view 7 (`Panel-Zoom`) as
  `driver-view-7.png`; the OMSI reference capture and side-by-side comparison
  covering the LCD, odometer, warning lamps, illumination, and text surfaces
  are still outstanding.

The keyword audit for the active E400 CFG found no completely unknown keywords
for the parser at the time. The remaining visual differences primarily involve
recognized but incomplete semantics.

## 5. Complete vehicle/model configuration coverage

- [x] Mouse-driven throttle, steering, and braking discard cursor positions
  outside the game-window bounds instead of saturating at an edge.
  `OpenBusMouseControlMappingProbe` covers in-window mapping and all four
  out-of-window edges; the probe and `OpenBus` target build pass. A live
  windowed-mode capture remains unverified.
- [~] `[mouseevent]` identifiers are retained on model parts, and configured
  vehicle key bindings are dispatched to the player script runtime as key
  state and optional key-specific entry points. Exact transformed triangle
  picking drives hand-cursor hover feedback, rechecking within 75 ms and on
  cursor, view, framebuffer, or vehicle-asset changes; clicks dispatch captured
  `trigger_<event>` / `trigger_<event>_drag` callbacks, matching
  `trigger_<event>_off` release callbacks, and the `I`-key clickable wireframe
  overlay. Scenery model-part `[mouseevent]` identifiers now survive prepared
  material batches; CPU screen-space triangle picking selects the nearest
  clickable scenery surface relative to vehicle clickables, then dispatches
  captured press/drag/release events to that placement's script runtime.
  Scenery clickables also drive the throttled hand-cursor hover feedback.
  `OpenBusMousePickGeometryProbe` covers barycentric depth, edge hits, culling,
  and degenerate triangles. Non-clickable scenery occlusion and live native
  interaction parity remain unverified; configurable key maps remain
  incomplete.
- [~] BUS asset references for `[paths]`, `[passengercabin]`, `[sound_ai]`,
  `[number]`, and `[registration_list]` are normalized and retained. The
  passenger-cabin CFG is now loaded for driver/passenger positions,
  illumination groups, and entry/exit path points. The `[paths]` CFG is now
  loaded for indexed path points/links, step-sound packs, and room-height
  transitions. `[number]` and `[registration_list]` files are now loaded
  separately in order and paired by entry index. AI vehicles select
  `[sound_ai]` when configured and fall back to `[sound]`; broader AI sound
  playback coverage remains incomplete.
- [~] `[registration_automatic]`, `[registration_free]`, and
  `[kmcounter_init]` now seed runtime registration and split odometer state.
  `[registration_automatic]` accepts presence-only and optional-prefix forms.
  Explicit registration/index overrides and deterministic automatic numbers
  are available; the spawn UI now preserves automatic plates when fleet-number
  lists exist. Selection and odometer state persist; full OMSI selection UI
  parity remains incomplete.
- [~] Bus-model `[collision_mesh]` records now build an ODE triangle collider;
  model `[boundingbox]` overrides the BUS box, `[nocollision]` filters a
  mesh-scoped collider, and the BUS box remains the fallback. Scenery
  collision also uses authored meshes, model geometry, or bounding-box
  fallback; installed-asset contact parity remains unverified.
- [~] Passenger-cabin CFG loading and a deterministic per-vehicle service
  runtime now cover waiting counts, timed boarding/alighting, dwell state, and
  seat occupancy. Legacy TTP calls and station-ID-only trips with complete
  directed StnLink paths can trigger scheduled AI-bus stops and boarding;
  waiting passengers are assigned an expected route and downstream mapped stop.
  Scheduled queues are shared by stop ID and render independently of the
  ambient AI pedestrian cap. Scheduled AI departures replenish depleted
  queues to their initial size, and player buses replenish the served stop
  after departing; both preserve larger queues when demand remains. Reserved
  riders spawn at their assigned authored waiting-area positions, even when
  those positions are set back from the route; F2 markers follow their live
  positions. Riders stay at their last rendered positions if the player
  departs before they board. Boarders animate from the roadside flank queue
  position through the configured cabin path into their assigned seat on both
  scheduled AI and player buses; the same passenger model identity is
  AI and player buses; the same passenger model identity is
  retained from the queue through boarding, the occupied seat, and alighting.
  Queue display and service reservation share stable rider and slot records;
  each bus selects its oldest matching rider without moving other riders.
  Terminal calls without an onward stop do not board riders or consume the
  shared stop queue. At destination stops, seated passengers animate from
  their assigned seat to the roadside before the
  seat is freed; when cabin path links are connected, boarders and alighters
  follow the directed passenger-path graph between the configured entry/exit
  and their seat. Shared queue consumption gives simultaneous buses distinct
  passengers and preserves each rider identity through seating; first boarding
  priority rotates independently among vehicles sharing each stop queue. A
  reserved boarder keeps its original queue slot while other buses board, and
  departures or service cancellation update the current shared count rather
  than restoring a stale per-bus snapshot. Returned riders retain their model
  identity in the shared queue, including when another bus has reserved a
  passenger, and keep their expected service and destination through reboarding.
  Demand exceeding the available waiting slots remains pending until a slot
  opens. A scheduled AI bus remains in service at its route end until final-stop
  passenger alighting completes.
  Boarding animations retain the exact timetable call index, avoiding a
  mismatched stop position when a route repeats a stop ID or shares it with
  another route. The player-bus retrigger latch also follows that exact route
  call rather than a stop ID shared by unrelated calls.
  TTP station offsets project onto the correct preceding spline entry, including
  subdivided and reversed runtime route segments.
  Waiting queues shared by stop ID render at the currently served timetable
  call when a bus is boarding, or otherwise at the nearest visible call,
  independently of asynchronous AI bus model loading. Waiting passengers have
  a subtle idle gait before boarding; active boarders and alighters use the
  full movement animation. Disconnected or incomplete cabin graphs fall back
  to direct seat-to-curb animation.
  Walking passengers now face the active path segment during cabin movement
  and use the authored endpoint orientation when movement completes.
  Waiting queues and boarding/alighting positions use the correct passenger
  side for left- and right-hand traffic maps, using the map's north-zero road
  heading for curb and queue offsets.
  Player buses board and alight at nearby mapped calls when stopped and
  direction-aligned. Player stop discovery is registered from matched
  timetable routes independently of the scheduled AI bus population; it still
  requires a loadable bus configuration and a complete routable route.
  Station-only timetables retain their authored line and destination, and
  ordinary spline stops no longer require a scenery-path index. Many trips
  remain unavailable when AI road-route construction cannot connect their
  checkpoints; expand route construction without fabricating stop positions.
  The timetable panel caches
  HOF matching and course/trip choices until the player, map, or registered
  routes change. Catalog diagnostics report HOF data, rejection counts, and
  samples of unavailable routes rather than repeating matching every frame.
  Passenger mass from authored `.hum` files now contributes to player-bus
  physics at each occupied seat's authored position. Physical fare transactions
  and audible coin output remain incomplete. Generic, short-lived coin visuals
  react to `GiveChangeCoin` calls. Map ticket-pack/currency records feed ticket
  and change-coin script macros for player and AI buses.
  Type-1 articulated buses now share one passenger service across lead and
  trailer sections: trailer seats participate in assignment/capacity, authored
  cabin links route passengers between section-local paths, each section
  renders and publishes its own seat/link variables, and player passenger mass
  is applied to the owning section's physics model. Native link-tag parity and
  live in-game boarding/alighting validation remain unverified.

  Passenger journey gaps to complete and validate:

  - [~] Seated passengers' authored `.hum` masses contribute to player-bus
    total mass and combined center of gravity at their configured seat positions;
    values are interpreted as tonnes. Each rider is represented by a fixed mass
    body, so detailed human inertia and native physics parity remain approximate.
    Validate acceleration, braking and suspension response in game.
  - [~] Waiting riders retain an expected mapped service and downstream stop
    in the shared queue; buses board only matching riders. Nearby directed
    pedestrian splines now generate world destinations before boarding, with a
    mapped-stop fallback. Route identity now prevents a same-key, same-line
    route variant from boarding a rider assigned elsewhere, and journey records
    retain exact origin/destination call indices. Queue storage is still shared
    by stop ID, but repeated calls in one route now place riders beside their
    assigned call with regression coverage for call separation and queue spacing.
    New riders are assigned round-robin across service routes before destination
    choices, so lines with more downstream stops do not claim a disproportionate
    share of a shared stop's queue. The physical population and reservations
    remain shared by stop ID.
  - [~] Waiting passengers on the player's line begin approaching the bus within
    20 m of any located stop, including calls outside the current service order.
    When stopped, service can activate at any matching line stop. Riders hold
    their last rendered positions when the bus leaves range; boarding remains
    door/service-gated. Queue-to-door movement follows a nearby directed human
    path when both endpoints connect within 2 m and 0.5 m vertically; maps
    search alternate nearby directed lanes when the nearest path cannot reach
    the door. Maps without a compatible path retain direct interpolation as a
    fallback.
    Approaches replan from the rider's current rendered position if the bus door
    target moves materially.
    Validate movement alongside the bus in game.
  - [~] Eligible riders approach distinct entry queue slots concurrently once
    the bus stops; ticket handling and boarding remain serialized, and movement
    pauses while alighters use the exit. Riders retain their last rendered
    positions if the player departs before they board. Spawn points use
    authored waiting areas or nearby pedestrian splines; no road-side fallback
    is used when neither is available. Approaches follow a compatible pedestrian
    path and replan after material door movement, with direct interpolation as a
    fallback when no connected path is available. Validate both behaviors in game.
  - [~] Ticket packs now retain purchase/stamping probabilities and ticket
    names, values, age limits and station limits. Eligible riders may buy the
    cheapest ticket and visibly walk to the first configured machine and any
    configured money/change points, then wait for driver `GiveChangeCoin` calls
    to cover modeled change. When selected for stamping, riders walk to the
    first configured stamper, pause, and return before boarding. Passenger cash
    is simulated; `GiveChangeCoin` emits a short-lived generic coin visual at
    the configured change point, falling back to the money point or ticket
    machine. Configured coin models, coin audio and native dispensing animation
    remain incomplete. Validate
    purchase probability, change accounting, machine use and door gating in
    game.
  - [~] Cabin traversal now uses the connected or fallback path length and a
    walking-speed-based duration, including the seating transition. Validate
    walking and sitting in game, including disconnected cabin-path fallback.
  - [~] Riders request their assigned stop within 200 m of their generated
    pedestrian destination, or the mapped stop if no spline was found,
    including later calls beyond an intervening stop. Normal destination-based
    alighting now checks each seat's actual exterior exit position on arrival,
    and fallback destinations retain their originally assigned world position.
    Equivalent services must have a nearby matching destination stop, and
    player-bus exits are rechecked during alighting if the bus drifts. Resolve
    terminal and cancelled-service unloading is forced even outside the normal
    destination radius; a runtime regression covers a cancelled rider whose
    destination is 1 km away. Validate forced exits in game.
  - [~] The active alighter can stand and approach a connected exit while it
    is closed, stopping up to 0.5 m short of the door along the path. Queued
    alighters now walk toward spaced waiting positions concurrently; only the
    head of the FIFO queue can exit, and promotion preserves its progress.
    Runtime regression coverage verifies closed-door waiting and FIFO promotion;
    validate the visual queue and exit-door behavior in game.
  - [~] After leaving the bus, alighters follow their assigned directed
    pedestrian spline when a short outward connector is available; connector
    search now spans the assigned forward route up to its generated destination
    while retaining the 0.5 m distance, height and curb-side checks. If that
    route has no safe connector, alternate directed paths are searched to the
    same destination with the same connector limit. Otherwise they disappear.
    Validate this conservatively constrained handoff in game.
  - [~] Focused probes cover ticketing, the 200 m destination rule, concurrent
    door-gated alighting, and conservative spline handoffs. An integrated
    runtime regression now follows an assigned rider from boarding through the
    destination request, alighting, and pedestrian handoff. Validate the full
    journey and proximity approaches in game.

- [~] The on-foot panel now selects a mapped line, ordered `.ttl` course,
  course trip, and first passenger-service stop. Player service follows that
  route and advances in `.ttl` order at the terminus; it stops at
  course end or when the player chooses to stop after the current trip.
  Disabling "Drive as an additional bus" targets one matching AI departure
  (route, departure time, and profile): a pending departure is skipped once,
  or an active bus retires at its next mapped stop; a bus without another
  mapped stop finishes its route. Indistinguishable duplicate
  departures cannot yet be matched to a particular course. Course parsing,
  trip progression, takeover-policy lifecycle, and stop-retirement handshakes
  have focused probes. Takeover matching now includes timetable key, departure
  time, and profile, with active and pending mismatch cases covered by
  `OpenBusMapTrafficRuntimeProbe`. A BRT Berlin UI smoke test covered
  selection, spawning, additional-bus mode, and the stop request; driving to
  the terminus remains unverified end to end. A 2026-12-14 Berlin-Spandau
  MAN DL05/HOF runtime reached `capture_ready` and reported timetable/HOF
  matching diagnostics, but no line, course, or trip was selected. The control
  API now provides an opt-in `select_player_trip` command over the eligible
  catalog, with application-time revalidation. A live selection, specific
  trip's eligibility, terminus behavior, and independence from AI route
  registration still require runtime evidence.
- [~] The spawn UI supports fleet number/registration selection and free-form
  overrides; the player’s choices persist in `OpenBus_vehicle_preferences.txt`
  in the launch working directory. Odometer state is persisted in
  `OpenBus_odometer_preferences.txt`; `OPENBUS_ODOMETER_MODE` selects a shared
  global counter or a per-model counter, with an optional configured initial
  value. Writes are checkpointed atomically every 30 seconds and at shutdown;
  at most the interval since the last checkpoint can be lost on abrupt
  termination.
  AI/network sections, remaining route/timetable/HOF behavior, and
  native schedule/ticket panel behavior still need implementation or explicit
  scoping; configured driver-camera selection is now available.
- [~] AI vehicles select the configured `sound_ai` bank with a player-bank
  fallback when it is absent; `VehicleConfigProbe` verifies both cases. Broader
  AI sound-event playback and sound-bank compatibility remain incomplete.
- [~] Unknown sound triggers are ignored rather than played; `SoundEngineProbe`
  verifies the unknown-event no-op and dispatch of `ev_bremse_hup`,
  `ev_bremszischen`, `ev_kompressor_ein`, and `ev_schluessel_steck`. Installed
  ADL E200 and AEG assets contain matching script events and sound-CFG trigger
  records; `Vehicle` forwards script event names to the selected sound bank for
  exact-name lookup. This establishes configured event handling, not the
  vehicle/bank pairing, playback timing, or audible native parity for the
  previously reported Cotterell run.
- [x] Model, BUS/vehicle, passenger-cabin, path, and scenery-object CFG diagnostics emit
  deduplicated per-source-file, per-keyword active/ignored summaries, with reasons for
  retained-only behavior such as `[smoke]`, `[terrainmapping]`,
  cross-vehicle cabin links, step-sound/room-height path records, and SCO
  description/editor metadata, map-light, complexity, and night-map records.
  Inline SCO model directives are summarized by the model CFG loader. Map
  `global.cfg` and base/Chrono tile records now have active/ignored/unknown
  summaries, including Chrono selector subrecords and spline-profile records.
  `sound.cfg` records also report active and unknown statuses. Per-occurrence
  logging is intentionally not enabled.

### Bus features requiring further work

The following OMSI BUS/model features are absent or only partially implemented.
The implemented portions should not be mistaken for full native behavior:

- Native cabin/door semantics. Timed boarding/alighting is
  connected to live scheduled AI/player bus stops, with movement following
  configured entry/exit path links
  when a connected cabin graph is available, fallback boarding/alighting
  animations between the roadside and assigned cabin seats, occupied seats
  rendered. Basic `[passengercabin]` seat positions, illumination groups,
  entries/exits, and path links are loaded and covered by
  `OpenBusVehicleConfigProbe`. When a
  connected graph exists, pathfinding follows one-way and bidirectional cabin
  links, and timetable offsets position stops within their mapped spline
  segments; detailed native door/aisle semantics remain unverified. Seated
  passenger mass from `.hum` configuration is applied at authored seat
  positions, but human inertia and live physics parity remain unverified.
- Native HOF route/path selection and timetable behavior beyond the current
  map player-trip workflow, plus stop announcements and arrival-board data.
  Basic `[paths]` point/link graphs and step metadata are loaded and covered by
  `OpenBusVehicleConfigProbe`.
- Native registration-selection UI parity and odometer behavior. Ordered
  number/plate pairing, automatic/free selection, persisted choices, the
  distinct `number`/`ident` strings, initial plate-text rendering, and live
  odometer publication are active; parser coverage remains in
  `OpenBusVehicleConfigProbe`.
- AI/network vehicle sections and coupling/cable behavior remain incomplete.
  Type-1 articulated player buses spawn, couple, step, render, and clean up their
  rear sections. Scheduled map AI buses now load and render a paired type-1 rear
  section that follows route bends from authored coupling anchors and mirrors
  basic movement/signaling variables; AI sections remain kinematic and do not
  use ODE articulation. AI collision sweeps and spawn clearance now include the
  route-following rear footprint; following/headway and junction-occupancy
  decisions still use lead-section geometry. The parsed marker alone does not
  enable pairing, which is driven by the `[couple_back]` reference.
- Non-OMSI font edge cases such as Windows-1252 glyph validation and remaining
  text format semantics remain. `[texttexture_enh]` alignments 0–5 and grid
  spacing are handled by the text runtime. The focused
  `OpenBusMapPlacementLabelProbe` verifies UTF-8/Windows-1252 equivalence for
  euro and accented glyphs, plus deterministic undefined-byte and malformed
  UTF-8 handling; native OMSI font/image parity remains unverified.
  `[interiorlight]`, `[light_enh]`,
  and `[light_enh_2]` have partial light-emission paths; their OMSI parity and
  remaining flags/fog semantics are incomplete. `[spotlight]` beams are
  approximate, do not cast shadows, and are limited to eight nearest per view.
- Complete OMSI input configuration and action semantics. Vehicle bindings
  can inherit `[vehicles]`/`[entry]` assignments from `Inputs/keyboard.cfg`,
  with OpenBus defaults for unsupported or absent assignments. The game
  `[game]`/`[entry]` `sim_pause` action also inherits its key and modifiers;
  other game actions and controller/axis contexts still need runtime mapping.
- Script macro HOF route, terminus, bus-stop, and global-string lookups are
  backed by the selected vehicle depot file. Ticket data comes from the active
  map ticket pack, vehicle seat counts from the passenger service, and timetable
  data from scheduled map AI buses. `GetHeightAbovePoint` raycasts through the
  live static collision world. Remaining providers are scenery bus-stop arrival
  queues; those macros return safe results and report unavailable provider data.
  `GetHumanCountOnPathLink` reports occupancy for the active simulated
  boarding/alighting passenger on authored vehicle-cabin path links. The
  simulation updates occupancy independently of rendering; map/scenery
  path-link occupancy remains unsupported.
- System trigger dispatch reports chassis contacts, passenger stop requests,
  and scheduled AI target and bus-stop changes. Rail-joint, repair, and
  refueling event sources remain unsupported.
- Predefined local variables now expose live ODE wheel/brake data, odometer and
  passenger counts, weather, collision details, and scheduled-map-bus values.
  Passenger door requests are published for the selected doors. Environmental
  lighting, surface IDs, fuel, train state, and other listed variables without
  a host simulation remain defaults or script-owned.

Done when unsupported configuration is visible in diagnostics and the README
claims only behavior that is active in the runtime.

### Documented keyword gap register

The reference documents cover more OMSI dialects than the current
vehicle-centric runtime consumes. The following records are documented but
are either unknown, parser-only, or missing their runtime behavior. Keep these
items separate from the active E400 completion work above so parsing a record
for alignment is not mistaken for supporting it.

#### BUS vehicle configuration

- [~] BUS-level `[fixed]` and `[scriptshare]` are explicitly diagnosed as
  unsupported; their runtime semantics are not implemented.
- [~] `[view_schedule]` and `[view_ticketselling]` entries retain their
  non-negative view indexes and labels, including repeated entries. The
  player timetable UI now offers selectors that jump to the associated driver
  cameras; native schedule/ticket panel behavior remains unimplemented.
- [~] `[friendlyname_inv]` and `[couple_front]` payloads are consumed and
  retained as metadata so later records stay synchronized. Native
  lookup/selection and front-coupling runtime behavior are not implemented;
  do not treat this parser support as feature parity. `OpenBusVehicleConfigProbe`
  verifies both payloads are retained verbatim, malformed records do not
  consume following keywords, and later supported records still parse.
- [~] `[cog]` coordinates are retained and its positive z value supplies the
  physics CG height when `[schwerpunkt]` is absent. `[schwerpunkt]` takes
  precedence regardless of record order, with a warning if heights disagree;
  nonzero horizontal offsets are explicitly reported but are not applied.
  Native precedence and horizontal CG physics remain unverified/incomplete.
- [~] `[rot_pnt_long]` now affects the steering-joint limit alongside
  `[inv_min_turnradius]`; the wheelbase fallback remains when it is absent.
  Native steering parity still needs live validation.
- [~] Vehicle-family `[rowdy_factor]`, `[boogies]`, `[ai_brakeperformance]`,
  `[ai_veh_type]`, and `[sinus]` are explicitly diagnosed as unsupported;
  their family-specific behavior is not implemented.
- [~] `[coupling_front]` and `[coupling_back]` XYZ points are retained with
  diagnostics, and `[coupling_front_character]` angle limits/type are retained
  with validation and transferred to the physics configuration;
  `[couple_back]` referenced vehicle path and boolean flag are retained.
  Initial rear-section placement aligns the authored coupling anchors, and
  type 1 two-DOF bus couplings now drive automatic player rear-section spawning,
  synchronized physics, ODE-pose rendering, and lifecycle cleanup. The rear
  currently has no independent drive/steering; its physics braking and
  suspension consume its own section's script variables.
  `[couple_front_open_for_sound]` is now retained and makes the spawned player
  rear section follow the player's interior/exterior sound viewpoint. This
  covers the player-listener side of the installed trailer comment; OpenBus
  does not model a separate trailer listener. AI coupling propagation and
  native gain/timing parity remain unverified.
  Installed AEG comments label the `[couple_back]` boolean `reverse`, but all
  installed `.bus` records found in the local scan used `false`; reverse
  orientation must remain unimplemented until a true example or runtime trace
  establishes the behavior.
  Type 0 three-DOF truck coupling, `[couple_back]` reverse-orientation behavior
  and AI coupling-sound propagation are not implemented;
  alpha/yaw and beta/pitch mapping remains an OpenBus interpretation without
  native parity validation.
- [~] Implement `[control_cable_front]` and `[control_cable_back]` for
  electrical/control-variable transfer between coupled vehicles. Their
  five-line records are validated and retained, and matching active cables
  transfer between uniquely referenced, already-loaded front/rear instances.
  The coupling-variable gate now follows the installed AEG example's documented
  `> 0.5` threshold, with probe coverage for active `0.75` values and the
  disconnected `0.5` boundary. Rear physics consumes its section's axle-brake
  and spring-factor script outputs; direct cable-to-axle mapping is not
  implemented.
- [x] Keep vehicle `[new_attachment]` and the rail/trolley records
  `[contact_shoe]` and `[rail_body_osc]` outside the supported runtime scope.
  BUS and vehicle files recognize these records and report explicit
  unsupported diagnostics; no attachment, rail-contact, or rail-oscillation
  behavior is applied.
- [~] `[registration_free]` supports editable vehicle-number and registration
  overrides in the spawn UI, including buses with configured fleet entries.
  Automatic registrations are no longer overridden by the selected fleet-list
  plate. Selections and odometer state persist; odometer writes use atomic
  replacement and periodic checkpoints. Native compatibility and testing
  against installed vehicle files remain outstanding as tracked in the E400
  comparison section.

#### Bus-model configuration

- [~] Complete runtime material semantics for `[matl_bumpmap]`,
  `[matl_envmap]`, `[matl_freetex]`, `[matl_lightmap]`, and `[matl_nightmap]`;
  one or more shader, blending, controller, or texture-binding stages remain
  incomplete. `[matl_transmap]` alpha sampling and its interaction with
  blended depth behavior, including `[matl_noZwrite]`, have regression
  coverage; representative
  OMSI visual parity remains unverified.
- [~] Vehicle runtime selects controller-driven `[matl_item]` states and
  applies supported auxiliary material properties. A standalone item without
  an explicit `[matl]` now warns and uses an implicit material at index 0.
  Independent item texture replacement and complete native item scope remain
  unimplemented.
- [~] Apply complete `[rendertype]`, `[fixed]`, and `[absheight]` semantics.
  Scenery `[rendertype]` now routes recognized named/numeric categories, and
  model `[fixed]` suppresses animation-parent inheritance while preserving
  local animation. Pre-mesh `[rendertype]` and `[fixed]` records now apply to
  the following mesh; scenery-model `[absheight]` is retained at object scope.
  Native pass/transform parity and broader `[absheight]` semantics remain
  unverified.
- [~] `[isshadow]` meshes now render with their authored transparent material
  and a ground-plane projection. Scenery model configs now also accept and
  retain the marker for their shadow-specific ambient path. Model collision
  meshes/bounds and `[nocollision]` now affect the bus ODE collider. Scenery
  collision has a separate supported mesh/box path; shadow grounding against
  elevated road surfaces and native scenery-shadow parity remain incomplete.
- [~] Basic `[illumination_interior]`/`[interiorlight]` controller-driven
  point-light shading, mesh assignments, and distance attenuation are active;
  their retained records are serialized in model-config JSON. A GPU probe
  covers color, zero strength, and near/far attenuation. `[light_enh]` and
  `[light_enh_2]` render base alpha-masked bloom effects and preserve their
  numeric payloads/mesh assignments in JSON. `[spotlight]` retains its twelve
  values and renders approximate script-selected beams. OMSI parity,
  enhanced-light flags/fog, and spotlight shadows remain incomplete.
- [~] `[origin_from_mesh]` uses source transform metadata when present and the
  parsed mesh bounds center as its pivot fallback; native pivot parity remains
  unverified.
- [~] `[smoke]` preserves its nineteen authored fields in model-config JSON;
  exhaust/particle emission remains unimplemented.
- [~] `[detail_factor]` is parsed, serialized, and scales projected-size fading
  for map scenery and vehicle-part reflection visibility; whole-vehicle
  visibility and native parity remain incomplete.
  `[tex_detail_factor]` is retained as a finite model-config value and included
  in model-config JSON; detail-texture rendering remains unimplemented.
  `[VFDmaxmin]` bounds are validated and its optional view-context flag is
  retained verbatim; VFD display-region behavior remains unimplemented.
- [~] Startup paint selection maps CTI texture slots through each model's
  `[CTCTexture]` default filename before resolving mesh textures. Matching
  default paints use their CTI item when available; the base model appearance
  remains the fallback. CTI `[setvar]` values are applied to vehicle variables
  before script initialization. Slot and variable substitution have focused
  regression coverage. CTI discovery uses declared `[CTC]` template texture
  directories when those directories contain CTI files, but index semantics
  and representative-asset parity remain unverified. Template/mapping
  metadata is also retained in model-config JSON.
- [x] `[entries]` validates its non-negative count against nonblank payload
  lines while retaining the original payload in source order. Regression
  coverage includes valid trailing blanks and malformed, missing, negative,
  under-counted, and over-counted entries.
- [~] `[texchanges]`, `[newtexchangemaster]`, and `[entries]` payloads are
  serialized in model-config JSON. Other texture-change counts and runtime
  replacement behavior remain unimplemented.
- [~] `[terrainmapping]` variable-length payloads are retained verbatim and
  serialized in model-config JSON; terrain/material rendering remains
  unsupported.
- [~] Finish OMSI-compatible `[texttexture]` and `[texttexture_enh]` font,
  vertical/layout, and alpha semantics; basic alignment and the enhanced
  font-height/visible-pixel grid modes are supported. Modes 3–5 center using
  font advances, with modes 4/5 resolving odd-pixel ties left/right. The
  fallback 5x7 renderer now scales multiline text to fit its complete block;
  OpenBus alignment includes inter-glyph spacing, with center/right regressions.
  Exact native spacing-aware parity and broader fallback glyph coverage remain
  incomplete.
  Font-directory indexes
  now refresh on directory timestamp changes and do not cache missing
  directories; regression coverage includes added and removed definitions and
  case-distinct paths. Missing lowercase authored-font glyphs first retry
  their uppercase OFT glyph, matching OMSI lookup; any other missing authored
  glyph uses the defined `?` glyph when available, then the first defined
  glyph. OMSI's behavior for other missing glyphs remains unverified. The
  OFT parser now decodes UTF-8 literals in the Latin-1 code range, alongside
  raw single-byte and numeric glyph identifiers. The no-OFT 5x7 fallback
  decodes UTF-8 sequences as single glyphs, draws `°`, preserves lowercase
  glyph shapes, treats `@` as a line break, and covers common ASCII and
  typographic punctuation, selected accented Latin-1 letters, German umlauts,
  `ß`, selected currency/legal symbols, common mathematical symbols, and
  directional arrows, punctuation dots, common Unicode spacing characters,
  selected Greek letters, and the micro sign; broader font parity remains
  incomplete. Text texture dimensions, modes, alignment, and color channels
  now use strict full-token numeric parsing; malformed dimensions, alignment,
  and color-channel prefixes are covered by regression tests and produce
  runtime warnings when rejected or defaulted. Out-of-range dimensions,
  alignment values, and texture-memory-limit failures are also reported.
  Cached OFT paths are checked by file timestamp and size, and cached misses
  detect changed OFT metadata even when the directory timestamp is unchanged.
  Existing text textures refresh when source strings change and recheck fonts
  when `Refresh_Strings` is requested; script font handles recheck on draw or
  `TextLength`. `TextLength` shares
  the authored glyph fallback rules with drawing, including lowercase-to-
  uppercase lookup and UTF-8 codepoint decoding; supported Latin-1 glyphs are
  resolved directly and unsupported codepoints fall back once. It reports the
  widest line for `@`/newline-separated text, matching rendering's line breaks;
  OMSI measurement parity remains unverified. Cached fonts also recheck their
  referenced color and alpha bitmap timestamps and sizes, causing refreshed
  text textures to reload changed images. Same-size edits with unchanged file
  timestamps may still be missed.

#### General CFG dialects

- [~] Add an image-adjacent texture surface CFG loader for `[puddles]`,
  `[moisture]`, `[surface]`, and `[NightMapMode]`. Spline-road rendering and
  approximate wheel grip use the wetness markers and byte-range surface types;
  texture `[NightMapMode]` now overrides the scenery material schedule.
  Explanatory text between sections is ignored, while invalid values and
  unknown sections remain diagnosed. Broader surface physics, native schedule
  variation, and SCO `[maplight]` lightmap generation remain incomplete. SCO
  `[maplight]` runtime point sources are parsed and rendered separately.
- [~] Passenger-cabin `[noticketsale]`, `[ticket_sale]`,
  `[ticket_sale_money_point_2]`, and `[ticket_sale_change_point_2]` locations
  and parameters are retained with unsupported-behavior diagnostics; the
  money/change interaction points retain finite signed x/y coordinate
  variations and an optional animation-parent mesh identifier. Passenger
  movement uses the configured point locations; variation and parent behavior,
  ticket-sale eligibility, machine interaction, and physical money/change
  handling remain incomplete.
- [~] Scenery SCO `[script]`, `[varnamelist]`, `[stringvarnamelist]`, and
  `[constfile]` resources now feed per-placement `init`/`frame` runtimes, and
  scenery `[visible]` controllers are checked during map drawing. The inline
  SCO model parser leaves these resource records and `[model]` to the SCO
  parser instead of reporting them as unknown model directives; external model
  CFG diagnostics are unchanged. Scenery `[mouseevent]` identifiers survive
  prepared material batches and screen-space picking dispatches captured
  press/drag/release events to the owning placement's script runtime. This does
  not yet provide script-driven animations, dynamic materials/textures, sound
  callbacks, or general `[varparent]` state inheritance. `[varparent]`
  is used to associate `[trafficlight]` signal heads with a parent controller's
  phase schedule; this does not provide general scenery-variable inheritance.
- [~] `[stamper]` index and xyz position, and `[linkToNextVeh]`/
  `[linkToPrevVeh]` passenger-path point indexes, are retained with diagnostics.
  Type-1 articulated lead/trailer sections now share passenger seats and service,
  traverse reciprocal cabin links in both directions, render occupants per
  section, publish section-local seat/link variables, and apply player passenger
  mass to the owning section. Native link-tag parity and live in-game validation
  remain unverified. Ticket-stamping interaction remains partial. Basic
  `[drivpos]`, `[passpos]`,
  `[entry]`, `[exit]`, and illumination records support stop-service seating
  and boarding animation, and connected authored cabin path links are used for
  passenger movement. Ticket interaction remains unimplemented.
- [~] Load `[pathlink_oneway]` and preserve its directed-link flag alongside
  ordinary `[pathlink]` records; `OpenBusVehicleConfigProbe` distinguishes both
  forms. Passenger movement follows connected directed cabin paths, and
  `[next_stepsound]` selects the authored pack for subsequent links. The runtime
  plays positioned one-shot footsteps from `Sounds/Passengers` while passengers
  move along configured links, with focused parser and audio-scheduler probes.
  Cadence (0.48 seconds), pack sample order (round-robin), exact native volume,
  floor transitions, and extended `[pathpnt]` fields remain unverified or
  incomplete.
- [~] Player sound CFG runs untriggered `[sound]` records with `[volcurve]`
  controls as ambient loops and applies their configured base gain. This
  enables authored window-dependent ambience (for example, `cabwindowopen`)
  without window-specific mixer logic. Triggered sounds evaluate and multiply
  their named variable curves during playback for player and AI vehicles;
  special-curve semantics remain incomplete.
- [~] Complete sound spatialization and control semantics for `[loopsound]`
  and `[3d]` beyond the current player sound loading/trigger path. Vehicle
  sound definitions retain independent IDs, positions, and controls even when
  ambient loops share a file; probes cover per-definition gain updates and
  stop/restart behavior. Native attenuation, orientation, and remaining
  per-record field semantics remain unverified.
- [~] Map AI lists, depot groups, bus stops, and station links are parsed and
  partially used for traffic and scheduled passenger service. Complete their
  remaining native semantics and `signalroutes.cfg` routing.
- [~] AI vehicle animation now detects steerable axles from the model's
  `axle_steering_<axle>_<side>` variables, and curve-speed limits account for
  vehicle length so buses and trucks slow modestly more than cars. Bodies
  continue to follow the authored rear-axle route; wider turns that leave the
  authored path remain open pending lane-boundary and collision behavior.
- [~] Parse map `environment/sky.cfg` `[sky_textures]` entries,
  `environment/clouds.cfg` `[cloudtype]` records, and a valid `[startdate]`
  from environment CFGs or `global.cfg`. The date initializes the setup
  calendar, including benchmark startup. Root `envir.cfg` supplies three
  day/twilight/night images and bounds; OpenBus now blends them by sun altitude
  as a documented screen-space approximation, with map-local sky as fallback.
  The helper `skybox.x` geometry, exact native stage selection, reflection
  integration, and visual parity remain open. Cloud data is retained but not
  yet rendered from the configured cloud assets.
- [~] Map-referenced `[currency]` and `[coin]` records provide coin values to
  change-coin script macros; coin rendering and passenger transactions remain
  incomplete.
- [~] Vehicle keyboard `[entry]` assignments are inherited from the
  `[vehicles]` section of `Inputs/keyboard.cfg` and exercised by
  `OpenBusVehicleInputBindingsProbe`; missing/unsupported bindings retain
  defaults. The game `[game]` `sim_pause` action now uses its inherited
  key/modifier binding, with a default fallback and section-isolation coverage.
  The installed keyboard profile assigns scan code 25 with no modifiers, which
  maps to P in OpenBus; other `[game]` actions, `[ctrl]`, `[axis]`, other input
  contexts, and complete native input behavior remain unsupported or unverified.
- [~] SCO `[nomaplighting]` is parsed and applied to suppress per-object map
  ambient, directional, upper-sky fill, and directional-shadow lighting;
  configuration and scenery-pass probes pass. Whether it also suppresses
  map-local point/spot lights is unresolved: OpenBus supplies those separately,
  and the native trace did not establish their filtering behavior. See
  [`OMSI_SCENERY_CONFIG_FINDINGS.md`](./decomp-investigation/OMSI_SCENERY_CONFIG_FINDINGS.md).
  Keep local-light filtering blocked until a renderer-side reference or
  controlled behavior comparison establishes whether those contributions are
  part of the flag.
- [~] Model-config `[crashmode_pole]` now parses the same finite, positive
  resistance and break-angle values already supported in the SCO, and applies
  model-config values when the SCO does not specify them. Focused parser and
  streamed-collision probes cover the external model-config path; native
  hinge/fall dynamics and broad asset parity remain unverified. Still open are
  SCO `[crossingproblem]`, `[joinable]`, `[mass]`, `[momentofintertia]`,
  `[newanim]`, `[splinehelper]`, and `[terrainhole]`; model-config
  `[LightMapMapping]`, `[traffic_light]`, and `[traffic_lights_group]`; and
  spline-profile `[length]`, custom spline-profile `[matl]` bindings,
  `[nightmapmode]`, and `[rail_enh]`. Some names have
  implementations in other contexts (for example, `[traffic_light]` data in
  SCO files and `[matl]` model materials); the missing scope is the context
  shown by the runtime warning, not the keyword globally. SCO `[approachdist]`
  is parsed for traffic signals, and SCO `[collision_mesh]` feeds supported
  scenery collision; native parity remains unverified. Terrain-hole investigation
  found polygon records in the installed model/cache path, but representative
  source/cache fixtures are not checked into this repository. OpenBus does not
  yet transform and clip those polygons into terrain meshes or establish
  corresponding collision and cache-freshness semantics. This is blocked rather
  than approximated with a coarse mask; see
  [`OMSI_TERRAIN_HOLE_FINDINGS.md`](./decomp-investigation/OMSI_TERRAIN_HOLE_FINDINGS.md).
  SCO `[complexity]`
  filters visual placements through `visibility.scenery_complexity_limit`;
  hidden objects are excluded before asset preparation while traffic paths are
  retained. Native settings parity remains unverified. `[newachse]`
  descriptive text lines are labels rather than configuration tags and are
  ignored; only identifier-like unknown axle fields are reported.
  Model-animation directives such as `anim_rot` and `anim_trans` are
  unbracketed operations inside `[newanim]`, not top-level CFG keywords.
  Likewise, labels such as `Scheiben` in an animation block are data/labels,
  not configuration tags; `anim_rot_x` is not a documented keyword in the
  checked-in format references. Do not add these strings to the unimplemented
  keyword backlog solely because a parser warning reports them. Model-animation
  divider comments beginning with `--` and descriptive labels in
  `[new_attachment]` blocks are ignored; only verified configuration tags or
  supported operation names belong in this register. The prior live warning
  count is not retained as a keyword count because warning tokens can include
  non-keyword text; re-audit source records before publishing a count.
- [~] BUS and map descriptions are retained; SCO descriptions are ignored by
  rendering and skipped as free-form blocks by both SCO and inline-model
  loaders, including keyword-shaped text. `[friendlyname]` is retained in
  vehicle, map, and SCO metadata. Global `[usrinfo]` is recognized as ignored
  installation/user metadata and its payload is skipped without retention or
  logging; `OpenBusMapConfigProbe` checks that the fixture payload is absent
  from diagnostics. BUS/vehicle, model CFG, and SCO loaders also recognize and
  skip `[usrinfo]` payloads without retention or logging; other config-family
  scopes and native handling remain unverified. Never copy real `[usrinfo]`
  values into logs, diagnostics, or source control.

#### Documented script API gaps

- [~] Timetable lookups: scheduled AI buses publish line and destination
  strings, ordered stop names, and selected `.ttp` arrival/departure profile
  times before script initialization. `.ttl` profile selections remain aligned
  with each departure, and `GetTTDelay` tracks schedule offset along the active
  route.
  `GetTTBusstopCount`, `GetTTBusstopIndex`, and indexed `GetTTBusstopName`
  return the active map timetable's passenger-stop data in both backends;
  `GetTTDelay`, `GetTTBusstopArr`, and `GetTTBusstopDep` now return schedule
  values in seconds. `GetTTTerminusIndex` uses the last mapped passenger stop as
  the route terminus, or `-1` when no stops are mapped. Native and Lua probes
  verify the lookups and stack contracts.
- [~] Ticket/passenger macros: `GiveChangeCoin`, `GetTicketName`, and
  `GetTicketValue` use map ticket/currency data and `GetHumanCountOnSeat` reads
  the current seat-occupancy variables. `GetHumanCountOnPathLink` reports the
  active boarding/alighting passenger's authored cabin pathlink, including
  when the bus is not drawn; scenery/world pathlink occupancy and ticket
  purchasing/payment remain unimplemented.
- [~] World lookup: `GetHeightAbovePoint` raycasts against the live static
  collision world and returns a safe zero with a warning when no provider is
  available. Vehicle probes cover provider results and stack behavior.
- [~] `GetArrBusLine`, `GetArrBusTerminus`, and `GetArrBusTimeDiff` read the
  ETA-sorted scheduled-traffic arrivals for the scenery object's parent stop.
  Arrival estimates use current speed and remaining stop dwell; other arrival
  sources and native timing parity remain unverified.
- [~] `int_haltewunsch` is dispatched when the bus comes within 200 m of the
  rider's generated pedestrian destination, or the originally assigned mapped
  stop when no pedestrian route was found. Requests can be rearmed after an
  intermediate stop; native timing remains unverified.
- [~] Native and converted Lua backends now preserve the top string on chained
  `(S.$...)` stores, and native system-macro dispatch enforces object-kind
  availability like Lua registration. A cross-backend probe covers chained
  stores. The native compiler also treats the observed `$++` token as a string
  no-op. Exact OMSI parity for string-store stack behavior, out-of-kind macro
  calls, and other unknown dollar-prefixed words still needs independent
  verification.
- [~] Verify OMSI parity for `NrSpecRandom`; OpenBus now provides deterministic
  seeded output, and both backends reject non-finite/out-of-range seeds with a
  once-per-runtime warning instead of performing undefined conversions.
  Its algorithm and range still need compatibility evidence.
- [~] The selected simulation calendar updates `Time`, `Day`, `Month`, `Year`,
  and one-based `DayOfYear` across midnight. Traffic density weekday classes
  now change at the selected calendar's midnight, including weekend and week
  boundaries; focused clock and density probes cover a Friday-night start and
  fractional start-time carry across midnight.
  Selected precipitation initializes `PrecipType`/`PrecipRate` for both
  scripts and rendering, and active vehicles refresh their local counterparts;
  both script backends have regression coverage.
  `NoSound` reports OpenAL context availability at startup and each frame,
  with Linux null/unavailable-driver probes; device loss and per-clip failure
  are not detected. `Weather_Temperature` and `Weather_AbsHum` now publish
  validated host-configured values through `OPENBUS_WEATHER_TEMPERATURE` and
  `OPENBUS_WEATHER_ABSHUM`; `AutoClutch` reflects the opt-in
  `OPENBUS_AUTO_CLUTCH` setting, without implementing drivetrain assistance.
  `SunAlt` can be set with `OPENBUS_SUN_ALTITUDE`, but is not computed from map
  location and time. `Pause` is connected to the `P` toggle and stops physics,
  traffic, passenger service, the simulation clock, and script frames while
  rendering continues. `wearlifespan` is vehicle-local, not a system variable.
- [~] `humans_count` now reports the passenger service's occupied-seat count,
  matching `passengers_onboard` for player and AI vehicles. Replace default-only
  values for documented variable families whose producers are absent:
  `AI_*`, `AI_Scheduled_*`, `GivenTicket`,
  `FF_Vib_*`, `Snd_*`,
  `Cabinair_*`, `Dirt_*`, `TrafficPriority*`, `Axle_Brakeforce_*`,
  `Axle_SurfaceID_*`, `articulation_*`, `boogie_*`, and
  `contactshoe_*`. After vehicle scripts update the `door_N` state, OpenBus
  mirrors it into `PAX_Entry#_Open` and `PAX_Exit#_Open` for passenger service.
- [~] `PAX_Entry#_Req` and `PAX_Exit#_Req` follow the selected door even on
  multi-door buses. Boarding uses the first configured entry; each alighter
  uses a reachable exit selected from the seat's cabin path, with a nearest-door
  fallback when paths are disconnected. Movement and animation use the same
  selected door and wait for its `PAX_Entry#_Open` / `PAX_Exit#_Open` state.
  Entry requests stop when no seat is available or due to be freed by an
  alighter, while an already reserved boarder keeps its request.
  Selection is deterministic rather than a complete native multi-door policy;
  simultaneous passenger movement and selection of alternate entry doors
  remain unimplemented.
- [~] Add runtime producers for documented vehicle/scenery/human strings and
  state such as `act_route`, `act_busstop`, `SetLineTo`, `yard`,
  `file_schedule`, `Refresh_Strings`, `Switch`, `LastMovedDist`, `PAX_State`,
  and `HeightOfSeat`, or document their supported default-only behavior.
  Scheduled AI buses now hold at each passenger stop after requesting departure
  until the script clears `AI_Scheduled_AtStation` to 0; other names listed here
  remain unimplemented or default-only.

Each item above needs a parser/runtime test or an explicit unsupported-status
diagnostic before it can be moved to the implemented baseline.

## 6. Rendering and platform completeness

### Map support

Implemented foundation: `global.cfg` and tile/terrain parsing, configurable
entrypoint spawn, map-wide traffic/lane indexes, and active-window loading of
terrain, scenery, and roads. Cached render assets remain loaded after leaving
the window; collision preparation runs on a worker and ODE publication is
limited per update. Supported scenery includes O3D models, external SCO
`[model]` CFGs, transmaps, and material alpha; tree preview cards and a subset
of `.sli` road profiles also render. These are not equivalent to full OMSI map
support; see the [README map scope](README.md#map-runtime-scope) for details.

- [~] Type-2 paths from installed spline profiles and tram-junction scenery
  now feed a distinct rail route graph, and a tested OpenBus route-motion
  primitive handles normalized throttle/brake input, open-route stopping, and
  closed-route wrapping. The app can register one listed `.zug` consist and
  advance its ordered vehicles together over a sufficiently long route using
  fixed spacing. An on-foot spawn UI also loads one `.ovh` player tram onto a
  discovered rail route only when its length fits the tram footprint and
  clearance. Open-route tram placement and stopping preserve half a vehicle
  length at each end; throttle is disabled and service braking applied when
  input is unavailable, while the panel reports speed and route progress.
  W/S control remains kinematic OpenBus-only behavior with fixed tuning, not a
  tram drivetrain. The separate AI follower now builds fixed consist spacing
  from each vehicle's configured length, admits a route only when it fits the
  full consist, keeps the lead vehicle within the open endpoint, and samples
  trailing vehicles correctly across closed-route seams. Actual traveled
  distance feeds wheel animation even across multiple loop laps. A shared
  vehicle-footprint helper now keeps the tram and AI rail asset checks aligned.
  `OpenBusRailVehicleRuntimeProbe` covers consist geometry, endpoint lifecycle,
  closed-loop sampling, and accumulated travel; `OpenBusRailConsistIntegrationProbe`
  verifies ordered `.zug` parsing through `.ovh` footprints into consist motion
  and rail-pose-to-vehicle placement conversion. Registration and per-frame
  rail motion now live in separate translation units.
  Rail spline indexing no longer requires a pedestrian path in the same
  profile. A production scene-loader probe exercises rail-only and mixed
  spline fixtures and builds a rail route. Passive Berlin-Spandau and
  Cotterell runs reached capture-ready and advanced 31 simulation seconds
  without error-level log entries; they did not validate train movement or
  establish native rail parity.
  AI rail registration now logs line-specific diagnostics for malformed records
  and unsupported sections, rejecting that consist instead of partially
  admitting it. Rail unit length prefers the authored bounding box and falls
  back to the span between both authored coupling anchors when the box is
  absent; the integration probe covers a no-bounds rail car. This is a
  conservative OpenBus layout fallback, not proof of native coupling physics.
  A short Bad Kinzau 3 benchmark loaded `Flirt.zug` and registered its four
  `.ovh` units on the discovered rail network using this fallback; visual/native
  coupling parity remains unverified. A 2026-12-13 OpenBus benchmark with 600
  warmup frames also registered the four units and completed six view captures;
  the inspected front and three-quarter views showed the player and road
  vehicles, not the rail consist, so this run does not verify rail rendering.
  `.zug` flags remain
  uninterpreted; train scheduling, physical coupling, and player operation of
  `.zug` consists are not implemented. The available OMSIDecomp checkout
  contains documentation only and does not establish native train scheduling,
  flag meaning, or coupling. Native rail path consumption and `[rail_enh]`
  remain unresolved. These probes are model-level evidence, not
  end-to-end render or OMSI-parity validation.

#### HK West Kowloon reported regressions

- [~] The Star Ferry terminus road no longer receives an unrelated yellow-line
  texture when multiple `[matl]` records share an index; an installed-map
  capture and material-binding probe cover that case. Imported scenery now
  uses white ambient material separately from authored diffuse colour, as
  observed in the installed OMSI mesh-material initialization. Pixel and
  X/O3D scenery probes cover dark diffuse values. Compare the black building,
  yellow/dark floor areas and dark junction surfaces in-game.
  The Star Ferry SCO's unhandled `[LightMapMapping]` enables tile-lightmap
  influence in OMSI, but its contribution to the reported appearance is
  unconfirmed. The former installed-map screenshot command depended on a
  legacy OpenGL probe that has been retired; equivalent Diligent capture
  coverage remains outstanding.
- [~] The Salisbury Road junction yellow box uses a zero-alpha O3D material
  with an alpha-tested texture. A cutout-only zero-alpha compatibility rule
  restores it in an installed-map capture; generated probes cover transparent
  texels and preserve zero-alpha blended materials. A second capture at the
  Star Ferry terminus junction also shows its yellow box and pedestrian
  crossings. Other junction decorations and native material-alpha behavior
  still need in-game comparison.
- [~] The blue plaza patch was water from a tile with interchanged northern
  water corners. Sidecar ordering now matches the neighboring HK tile and the
  water clearance sampler; an installed-map capture no longer shows the patch.
  Other missing scenery still needs identification. The installed map's
  `tst_walkway.o3d` references `pccw2.bmp`, absent from its package and the
  global texture folder but present in another scenery package; do not assume
  an arbitrary cross-package texture is the correct replacement. The 164
  duplicate spline-attachment IDs reported by the HK map affect unique-ID
  references and traffic-path indexing, not the independent visual placement
  pass; a streaming probe covers both behaviors and the diagnostic now
  distinguishes them. Scenery and spline texture lookup also supports the
  documented `subfolder/texture/file` layout for a `subfolder/file`
  reference; spline collision uses the same local layout for surface data.
  This does not resolve the missing `pccw2.bmp` package dependency.
- [~] Tree previews and scenery mesh base textures select seasonal textures
  from map date ranges and switch to `WinterSnow` when ground snow is present,
  with cached path discovery, asynchronous texture loading and ordinary-texture
  fallback. CPU and indirect rendering probes cover runtime transitions, snow
  clearing and alternate extensions. Exact native date-boundary and snow
  thresholds remain provisional; terrain and spline textures are not included.
- [~] Missing or invalid sounds warn once per failed path and are retried at
  most once per second, allowing recovery after a file is repaired or added.
  Failed triggered loops remain pending until playback succeeds or the loop is
  stopped; failed one-shots are not replayed automatically.
  Audio cache keys and diagnostics use UTF-8 paths, including vehicle sound
  paths outside the system's legacy code page; focused probes cover recovery
  and repeated loop playback in Unicode directories.
  The reported Dennis Eniro500 slow engine WAV is absent from the installed
  assets; no substitute is selected.
- [~] Transparent scenery uses a depth comparison that permits signal lenses
  coplanar with their opaque housings. A script-driven coplanar light probe
  covers the rendering regression; validate the installed signals in-game at
  near and far distances.
- [~] AI vehicles interpolate route distance and lateral offset between worker
  updates for rendering, including wheel travel and steering, without changing
  authoritative traffic simulation.
  The presentation probe covers retargeting, discontinuities, loops and a
  turn. A six-second HK West Kowloon benchmark at 2 Hz spawned road traffic
  and shut down cleanly; validate visually at low worker rates, including
  spawn/despawn, scheduled bus passengers, mirrors and dense junctions.
- [~] Leaving the player bus now converts chassis rotation to the vehicle
  placement yaw rather than the traffic navigation heading. The camera-math
  probe covers multiple headings; live exit/re-entry on a sloped road still
  needs validation.

#### Keyword support audit (current implementation)

- `[map]` and `[entrypoints]` are loaded; entrypoint zero is the default, with
  indexed selection through `OPENBUS_MAP_SPAWN` and an indexed spawn listing
  when it is unset. Legacy `OPENBUS_MAP_ENTRY` index/name selection remains
  available. The first `[groundtex]` record is the terrain
  base; verified numeric `.map.<index>.dds` sidecars are decoded as alpha masks
  and composite subsequent ground-texture layers per tile.
  `OPENBUS_MAP_GROUNDTEX`
  still provides a uniform preview/debug override. Repeated `[groundtex]` detail
  images are multiplied over their albedo. Static `.map.LM.bmp` sidecars are
  sampled across the full terrain tile with grid-derived UVs and follow
  environment brightness. This is an OpenBus approximation; native UV and
  consumer semantics remain unverified. Generated variable-terrain lightmaps
  and seasonal changes remain unsupported.
- `[version]`, `[terrain]`, `[object]`, `[spline]`, `[spline_h]`,
  `[splineAttachement]`, and `[splineAttachement_repeater]` have typed parser
  paths. Ordinary objects, road strips, and spline attachments have runtime
  paths. SCO traffic paths on unreferenced spline attachments are indexed
  map-wide before their source tiles stream in. SCOs marked `[onlyeditor]` are
  omitted from map rendering;
  object labels, spline skew behavior, cross-tile attachment chains,
  and repeater-master resolution remain incomplete.
- `[carpark_p]` markers select a static SCO from the map's `parklist_p.txt` at
  their map transform. Duplicate entries retain their selection weight, and
  `OPENBUS_CARPARK_CHANCE_PERCENT` controls deterministic occupancy (default
  50%). Numbered labels select `parklist_p_<index>.txt`; missing entries are
  reported. `[entrypoint]` SCO markers are retained as editor metadata, while
  playable spawn positions continue to come from the already-supported global
  `[entrypoints]` records.
- `[attachObj]` fixed fields and version-dependent IDs are parsed and retained,
  including non-destructive typed attach-point/rotation values while preserving
  raw fields and opaque label counts. Static rendering resolves parent IDs,
  ordered SCO/model `[new_attachment]` definitions, and child rotations; missing
  parents/anchors and cycles are skipped. `[water]` markers and binary
  sidecars are parsed/validated and rendered as translucent tile quads. Map-local
  `water.tga`, `water_bump.bmp`, and `water_envmap.bmp` are used when present;
  animated waves, coastline geometry, and OMSI visual parity remain incomplete.
  Water remains visual-only, not collision.
  `[variable_terrain]` and `[variable_terrainlightmap]` marker presence is
  parsed and reported. Static `.map.LM.bmp` sidecars render as per-tile
  nightmaps using independent grid-normalized UVs; runtime terrain edits and
  dynamic lightmap generation are unsupported.
  `[varparent]` editor ordinals are retained separately from placement IDs and
  checked against tile `Object Nr.` labels; only the traffic-signal parent
  association is consumed at runtime. `[rule]`/`[kill_rule]` apply the supported
  group-specific speed, density, priority, and vehicle-access fields; their
  remaining native semantics are not implemented. `[spline_terrain_align]`
  provisionally tilts marked ordinary, attached, and spline-row scenery to the
  sampled terrain normal without
  changing placement height; OMSI parity is not yet verified.
  `[spline_terrain_align_2]` spline data remains preserved but unsupported.
- Chrono tile parsing retains the complete source lines and comment/version
  and types `[selobject]`/`[selspline]` IDs. Date-ranged tile variants are
  selected using inclusive `[startdate]`/`[enddate]`; variant records are
  merged with the base tile by ID (matching records replace, new records
  append), and all active scenario tiles are merged sequentially in sorted
  config-path order. `[selobject]` supports `[delete]`, `[typ]`, and `[relabel]`
  for scenery, attached objects, and spline attachments.
  `[selspline]` supports `[typ]`, selector `[rule]`/`[kill_rule]`, and deletion
  of isolated splines with no local link references or attached placements;
  other deletes are reported and skipped. Cross-tile references, overlapping-
  event precedence, and native visual/runtime parity remain unverified.
  Global identity/description, version, background/map-camera data, marker
  flags, seasons, and traffic-density records are retained as metadata;
  `[worldcoordinates]` also selects the OpenBus tile transform described above,
  while its native absolute origin and geographic interpretation remain
  unverified. The traced native row-width helper differs from the current
  symmetric `cosh` approximation. Direct substitution made
  `OpenBusMapCoordinatesProbe` fail its Bristol cross-row road-join assertion;
  after restoring the approximation, the probe passes. The traced angle formula
  maps finite inputs into (-90, 0) degrees, unlike conventional inverse
  Mercator; the tile coordinate frame or a missing transform is unresolved.
  Defer changing the runtime mapping until reconciled against OMSI behavior.
  Timetable/HOF and AI-list state have partial runtime support, as described
  below. Unsupported
  `global.cfg` and tile sections retain
  their raw payload lines with source line numbers; their runtime semantics
  remain unimplemented.
  `.map.water` presence and count-plus-four-float records are decoded and
  validated; the inferred corner ordering is covered by neighboring-tile tests.
  Map-local water albedo, bump, and environment textures are supported, but
  exact OMSI water shading and animation remain unverified.
  `.map.LM.bmp` images are decoded and applied to static terrain layers as
  OpenBus nightmaps with a grid-derived full-tile UV transform; native
  lightmap-use semantics remain unverified. `.map.terrain_0.rdy` files are
  inventoried and reported as unsupported; their payloads are not decoded or
  rendered.
  Unimplemented bracketed sections in tile files and `global.cfg` now produce
  line-numbered warnings and preserve each section's opaque payload lines;
  no runtime meaning is inferred from them.

#### AI vehicle and human traffic

- [~] Spawn random road traffic from configured `.ovh` entries in modern
  `ailists.cfg` road groups on connected `[path]` type-0 road splines and
  point-backed scenery-object road paths; `.bus` vehicles
  are reserved for the separate timetable-route AI bus pool. `.ttl` departure
  times are attached to their `.ttp` trip metadata and matched buses now wait
  for their next scheduled departure before endpoint admission. Midnight
  rollover is handled; an active bus advances to the next departure only after
  it departs, and missed trips are skipped when its route completes. When a
  route receives multiple pool buses, its sorted departures are partitioned
  across them so each scheduled departure has one owner. Native density
  units/interpolation remain provisional. Startup builds a bounded pool from
  connected road lanes with a forward continuation; isolated splines and
  terminal dead ends are excluded. Road vehicles can enter on connected
  internal lanes at clear, off-screen interior positions in the current active
  tile window, including tiles activated later during streaming. Spawn
  candidate tiles are derived from sampled world positions rather than the
  owning spline tile, so splines and point-backed scenery paths crossing tile
  boundaries can use the active tile containing the candidate. Initial pool
  construction prioritizes routes with candidates in the current active tiles,
  verifies candidate positions against the active window before local-priority
  admission, then fills remaining capacity with map-wide routes. Candidate
  positions keep a vehicle-sized margin from spline endpoints, remain over
  50 m plus vehicle radius from the camera, and preserve collision clearance.
  Scheduled buses remain restricted to connected endpoints or their authored
  timetable origins. Population changes unload vehicles off-screen;
  route-complete actors are recycled from the bounded pool, resetting route
  progress, speed, and junction-wait state. Road actors outside active tiles
  release their population slots, and inactive pool vehicles can rebuild
  routes from local connected lanes as tiles stream in. Scheduled buses retain
  their timetable routes and pause outside active tiles. The startup pool
  remains the hard capacity; validate long-distance streaming and population
  refill in-game.
  Focused validation during the compatibility audit passed 15/15 AI-traffic,
  worker, junction, queue, and articulated-traffic probes in the existing
  Windows x64 Ninja build. These checks do not establish native density
  semantics, actor-retirement parity, or a matched OMSI result.
  When no complete timetable match exists, a route following at least two
  consecutive entries from the timetable's first checkpoint may use an
  explicitly logged, itinerary-inaccurate prefix fallback. It stops at the
  matched prefix end and does not register player passenger stops for the
  incomplete itinerary; missing checkpoints and disconnected transitions are
  never skipped or synthesized.
- [~] AI vehicles advance with lookahead speed control along directed authored
  lane paths, including scenery junction paths, matching the cyan F2 geometry.
  Matching endpoints connect within 0.5 m horizontally and vertically; road
  vehicles blend small position and heading mismatches between adjacent road
  splines, while retaining authored junction-path curves; rendered yaw follows
  the sampled path tangent. Vehicles make seeded straight/left/right choices
  filtered by minimum turn radius. Normal acceleration/braking limits are
  1.6/3 m/s^2, bend speeds target at most 1.8 m/s^2 lateral acceleration, and
  curve speed has a 2 m/s
  floor (capped by cruise speed); routes beyond the minimum turn radius remain
  rejected at route selection. Following uses a speed-dependent
  1.5 s time headway and 2 m standstill buffer. Oriented swept footprints
  prevent advancement through player/AI/static vehicles. Same-route following
  respects route order across spline boundaries so a rear vehicle's reservation
  cannot block a leader on a curve. A gap- and relative-speed-based following
  target and a gentler signal approach envelope damp speed changes while retaining swept
  collision and stop-line safeguards. Conservative crossing reservations
  age blocked junction movements at 8 priority points per second (capped at
  255). Stopped actors queued at a signal or behind the player/AI bus reset their
  stuck timer, and pending removals are canceled while that wait remains valid.
  Any vehicle part (front, center, or rear) inside a junction counts as
  committed. Approaches check the full junction connector and exit clearance
  before entry, preventing a queued merge exit from leaving a vehicle stopped
  across the main road. Committed vehicles use physical swept clearance within
  the junction instead of the larger approach headway, and accrued wait
  survives approach movement while a junction path is in lookahead. Regressions
  cover queued T-junction exits, right-turn wait aging, clearance, and
  no-overlap. Vehicles return to endpoint queues only after an unconnected
  endpoint is off-screen; population reductions happen off-screen.
  Regressions exercise actual left/right turns below 4.5 m/s on 10 m curves,
  radius rejection, following gaps at different speeds, stopped-player-bus
  avoidance, crossing progress/separation, long-frame
  blockage, crossing wait-age priority, right-turn merge clearance, and
  four-approach no-overlap/progress. Crossing reservations distinguish
  same-direction traffic on a curved shared path from conflicting movements.
  SCO signals linked to road paths now use native stop/jump conditions,
  initialize their shared cycle from map time, and treat dark state 12 as
  permissive; regressions cover route-start, loop-wrap, conditional stops,
  jumps, and player approach-distance requests. Native stop-line fidelity,
  sign-specific controls, right-of-way parity and deadlock recovery at live
  junctions, same-direction overtaking/lane changes, and physical player-to-AI
  collision response are listed in the remaining-work checklist below.
- [~] Match timetable bus paths against the complete ordered `.ttr` track-entry
  sequence, including repeated scenery-object IDs and their path selectors, and
  try up to 16 feasible route seeds per endpoint using each bus model's minimum
  turning radius. Exact timetable-selected SCO paths can bridge up to 2.5 m of
  vertical endpoint offset when horizontal position and heading align; the
  route copy is height-aligned without changing ordinary traffic connections.
  Only routes with parsed departures are eligible for scheduled dispatch.
  Constrained route searches reject dead-end routes that fail to complete the
  required timetable sequence instead of treating a short common section as a
  complete trip.
  A bus now selects the earliest departure at or after the configured starting
  hour rather than waiting for the first time in the timetable on the next day.
  When no full route match exists, a connected route following at least two
  consecutive entries from the timetable's first checkpoint can be dispatched
  using that timetable's departures; startup logs identify this as an
  itinerary-inaccurate prefix fallback. It stops at the matched prefix end and
  does not register player passenger stops for the incomplete itinerary.
  Complete timetable matches are preferred over these fallbacks, so a partial
  match cannot hide a later complete route. Road traffic paths authored inside
  placed scenery objects retain the parent object's map ID and path index,
  allowing repeated timetable `.ttr` entries for junction paths to match the
  directed lane graph.
  Repeated checkpoints on ordinary map splines are collapsed to one route
  segment; distinct placed-scenery paths retain their individual selectors.
  A live Cotterell run still reports three complete routes and seven partial
  itinerary fallbacks, so unrepresented or disconnected map paths remain.
  A live Cotterell startup recognized complete routes for line 12, U28, and one
  U18 trip; other candidate trips remain explicitly logged as partial
  timetable-origin prefix fallbacks rather than timetable-faithful. A one-bus
  live run departed line 12 from endpoint spline 14089 at minute 483, emitted
  progress at 100 m intervals
  through 700 m, and reached its open route end after 785.68 m. Full OMSI
  schedule parity and the remaining partial map routes still need validation.
  An earlier diagnostic found seven suffix-only candidates omitting 121 or 146
  earlier checkpoints; the current prefix fallback instead starts at the
  timetable origin and reports incomplete itineraries explicitly. A bounded
  authored-origin graph check reports the
  longest ordered timetable prefix reachable from each unmatched trip's
  starting checkpoint. A live Cotterell startup found one X18 trip matching
  73/205 checkpoints from spline 10433, lane 5, before the graph disconnects
  at spline 10811; this confirms the fallback is not caused only by a suffix
  search. The direct-transition diagnostic found zero road lanes for spline
  10811, and an exact search of the installed Cotterell `.map`, `.sco`, and
  `.ttr` files found that ID only in `Uni_Ctrl.ttr`. The next represented
  checkpoint, spline 10813/path 5, is not reachable directly from spline 10810
  either. This points to an absent map source record and a real graph break,
  rather than a turn-radius limit; do not silently skip it and label the route
  complete. Scenery placement resolution now reads SCO metadata without
  loading off-window render assets. Direct, `[attachObj]`, and spline-attached
  scenery road/human paths are indexed map-wide with their authored object and
  path selectors, and active-tile loading avoids duplicating those lanes.
  Water clearance is retained; off-window terrain-height and terrain-alignment
  parity still need validation before treating disconnected timetable routes
  as complete.
  A live HK West Kowloon 8P diagnostic matches only 5 of 53 represented
  checkpoints and reports a 68.3 m horizontal gap from spline 1596658 to
  1583971. Map-wide indexing now includes scenery-object `[path]` lanes,
  including unreferenced attachments, and human journey candidates come from
  the indexed lane network rather than only map splines. A focused fixture
  verifies an off-window SCO-only attachment can seed a pedestrian journey
  while retaining its object, source-tile, and path identity. Recheck the
  disconnected timetable transition with these lanes available; retain the
  exact-match diagnostic rather than relaxing route matching. Off-window
  terrain-height and terrain-alignment parity still need validation.
- [~] Spawn and move human actors on nearby type-1 spline routes using
  passenger-density settings. Configured `.hum` model first-LOD meshes now
  render at actor poses, uniformly scaled to the declared human height while
  preserving mesh proportions; the first `[humangeom]` value is foot distance,
  not body width. `.hum` and model CFG parsing, mesh parsing, and texture
  decoding run asynchronously, while Diligent Vulkan uploads remain on the render
  thread. Native animation and visual parity remain incomplete. Active human
  footprints are included in road AI's swept-path obstacle set, so vehicles
  yield rather than pass through pedestrians. Pedestrians also stop/resume
  around occupied vehicle footprints, but have no physical collision response
  or configured model animation. Density reductions defer hiding a pedestrian
  until it is off-screen; increases admit preallocated actors only at clear
  off-screen path positions, advancing inactive actors invisibly until a safe
  admission point is available. Startup retries a bounded number of route
  candidates and wraps looping spawn distances before open-route endpoints;
  routes with no usable
  distance after the endpoint margin are rejected instead of stacking actors
  at the route start. The traffic runtime probe exercises repeated in-range AI
  and human placement, fills requested four-actor AI and human populations
  using bounded route candidates, and covers route-specific actor creation,
  movement, endpoint margins, unusably short routes, out-of-radius rejection,
  and vehicle yielding to pedestrian footprints.
- [~] Load and render `.hum`-referenced pedestrian models. Configuration,
  mesh parsing, and texture decoding run asynchronously, with Diligent Vulkan uploads on
  the render thread. AI road vehicles now render configured `drivers.txt` `.hum`
  models at the vehicle's configured driver position through the shared human
  render/shadow passes. `OpenBusAiDriverPlacementProbe` verifies seat
  transformation, eligibility, and a distinct motion-history key. This seated
  pose is an OpenBus visual approximation; native driver animation and live-map
  visual validation remain open.
- [~] The `.hum` loader reads all 22 numeric coordinates in `[links]`;
  ambient-human gait phase uses the authored `[walk_param]` step length,
  upper-arm beta angle, arm-swing multiplier, hip-sway setting, and
  waist-animation setting; focused GPU regressions verify each animation
  control. The authored right-shoulder coordinates in `[links]` also set the
  arm pivot, mirrored for the other side, when valid; the right-hip coordinates
  similarly locate the approximate hip-sway pivot, and right-knee coordinates
  set the approximate lower-leg gait pivot. Right-elbow coordinates set an
  approximate forearm flex pivot during walking; right-hand coordinates
  similarly set an approximate wrist pivot for hand flex; neck Y/Z coordinates
  set an approximate head-stabilization pivot; and waist Y/Z coordinates anchor
  the gait-linked torso lean. Focused parser and GPU regressions cover the knee,
  elbow, hand, neck, and waist pivots. The runtime now forwards finger, neck,
  and waist values by name rather than mixing their positional arguments.
  Pedestrian O3D weights and negative `[setbone]` bindings now drive an
  approximate 13-bone GPU gait, with procedural fallback for meshes without
  usable weights. Invalid weight records are reported and skipped; some
  installed meshes use indices beyond the decoded vertex array, so their
  mapping and native weight semantics still need investigation. Hidden-GL
  smoke tests render installed Woman01, Woman03, and MeCaT04G02 models in both
  poses; validate joint alignment and visual parity in-game. Generic
  vehicle and scenery skeletal skinning remains unsupported. Seat height,
  mass, voice, and age remain for passenger boarding work.
- [~] Pedestrian skin preparation now retains valid authored influences when
  other records are invalid, infers missing or ambiguous vertices and their
  coincident seams, and normalizes authored joints with their meshes. An
  installed sample had three unweighted vertices; another had 17,173
  out-of-range records but complete valid vertex coverage. Their native
  out-of-range index semantics remain unverified. Hip motion now uses a small
  bounded vertical-axis twist instead of sideways body roll. Focused CPU and
  Diligent Vulkan probes pass, and Cotterell and Bad Karlstein load and render
  humans. Close-up CPU-rendered standing and four walking phases of three
  installed models preserve recognizable shapes and upright torsos; live
  close-up walking and OMSI-native visual parity still need confirmation.
- [~] Real-map benchmark smoke checks load type-1 human paths and spawn the
  configured population on installed Bad Karlstein and Cotterell maps. Bad
  Karlstein exposed 166 human-path splines and queued two actors, with one
  active at its sampled density of 0.68; Cotterell exposed 168 paths and
  activated both queued actors at density 1.0. Spawn logs confirmed placement
  on human splines at clear off-screen positions. These checks do not establish
  the meaning of every path field, continuity at every authored spline join,
  density interpolation parity, or representative in-game visual quality;
  those validations remain open.

- [~] Apply road and passenger traffic-density schedules to their respective
  population targets using provisional linear interpolation and endpoint
  clamping. Density changes now defer population transitions until off-screen
  positions are available and route footprints are clear. The startup road
  pool reserves each unscheduled group up to its maximum active target across
  configured hours and weekday classes. There is no fixed active population
  cap; separate group peaks can make the queued pool larger than any one
  simultaneous target. Split-peak and uncapped interior-rounding regressions
  cover the reservation logic. Weekday schedules derive their starting
  weekday from the map
  system calendar (`Day`, `Month`, `Year`, and `DayOfYear`); the date and time
  variables advance with elapsed simulation time. Native road/passenger
  interpolation and bounded target consumers are now traced statically; verify
  second-value units, endpoint-flag defaults, empty/malformed behavior,
  update cadence, factor semantics, and time-of-day policy before treating the
  behavior as OMSI-compatible. Native `unsched_trafficdens.txt` schedules and
  their weekday/Saturday/Sunday classes are also traced. OpenBus now ignores
  density points without a preceding `[set_day_of_week]`; explicit mask 0
  populates each still-empty class, and the first non-empty matching curve
  wins per class. `OpenBusMapUnscheduledTrafficDensityProbe` covers omitted
  masks, the Westcountry3 `Taxi` mask-0-before-mask-2 pattern, overlapping
  masks that populate separate classes, and empty curves. This resolves the
  statically identified class-selection mismatch, but no paired runtime
  actor-count comparison was collected. Adstow has a similar density record
  but no matching unscheduled vehicle-group declaration. Valid exact-date
  `[holiday]` records in `Holidays.txt` now select the Sunday density class
  across simulation-date rollover. Date-range `[holidays]` records are
  diagnosed but not applied because their native density effect is unverified.
  Global road/passenger curves now average adjacent values at equal timestamps,
  matching the static trace. `[AIPassFactor]` now defaults to 100 and scales
  the sampled passenger curve for initial target sizing, maximum pool sizing,
  and live target updates. Empty curves retain the existing fallback.
  Passenger group/state membership and seat-reservation behavior remain
  incomplete. `[AIMaxCountRandom]` now defaults to 100 and scales the selected
  road-density sample for initial and live targets and startup-pool sizing.
  The decomp trace does not establish its absent-tag default; 100 is OpenBus's
  neutral fallback. Endpoint-flag defaults, other group-factor effects, and
  final actor counts remain open.

#### Remaining AI traffic implementation

The entries above describe current behavior and its test coverage. These are
the outstanding implementation and validation tasks:

- [~] Resolve false junction yields and roundabout entry conflicts without
  weakening collision checks. A focused roundabout follower case now exercises
  equivalent circular paths with different start points; rigid vehicles can
  recognize the shared flow, while articulated vehicles retain conservative
  conflict handling. A separate simultaneous-merge experiment with two 10 m
  vehicles approaching a shared exit at 60 and 90 degrees previously reproduced
  a collision-sweep deadlock near the exit. The runtime probes now exercise
  simultaneous two- and three-vehicle merges, staggered arrivals, both actor
  orders and physical clearance. A three-way crossing also verifies that the
  reported priority blocker is the vehicle imposing the nearest stop, regardless
  of actor order. A close parallel-path case checks for both physical clearance
  and spurious junction-yield states; a concentric roundabout case also checks
  adjacent curved lanes in both actor orders.
  Route grouping now distinguishes trimmed copies of a spline with different
  distance origins or segment boundaries, preventing a vehicle behind from
  being mistaken for the leader. The driving probe checks both actor orders,
  both spline directions, cached and uncached route metadata, and safe following.
  A synthetic roundabout-entry case with a 10 m truck checks that circulating
  traffic proceeds without being blocked and both vehicles retain clearance,
  in both actor orders, and requires the truck to clear the entry. The case also
  covers stopped, restarting and scheduled-stopping circulating vehicles. F2
  direction-arrow candidates are now spaced per path rather than across the
  entire overlay, so short paths are not skipped based on earlier geometry; the
  direction probe checks path-local placement. Clipping and subpixel projection
  can still suppress an individual arrow. Validate
  roundabout entry, smooth turns, wheel directions and the path overlay in live
  traffic on the affected map and another representative map. A heading-only
  interpolation experiment at point-path seams failed an existing close-clearance
  bus/car turn probe and was removed; smoothing needs a clearance-aware solution.
  A synthetic entry-loop route also showed return-path interpolation affecting
  the initial approach. Simply disabling it was rejected because offset
  pedestrians can jump across obstacles at the seam. A seam-sweep experiment
  was removed after review: its sampled chords could miss intermediate route
  segments, reject valid overlap escapes, and fail on multiple wraps. Existing
  pedestrian movement still checks only substep endpoints, so seam tunnelling
  remains possible: an offset point-path loop can jump from approximately
  `(0, 0.5)` to `(0.5, 0)` across an obstacle at `(0.25, 0.25)`.
  A safe correction needs lap-aware state through simulation
  and presentation and clearance checks along the actual traversed route,
  including short segments, offsets, existing overlaps and multiple wraps.
  The application now snapshots pedestrian obstacles before adding pedestrians
  as road-traffic obstacles, so pedestrians no longer block themselves or each
  other; validate this behavior in-game. Also investigate
  seam segment selection: `lower_bound` selects the preceding segment when
  the loop start exactly equals a segment end, which may misclassify the
  outgoing segment or use the wrong interpolation window.
- [~] Implement and validate the native global AI-list settings
  `[AIPriorityScheduled]` and `[useLowAIList]`. `global.cfg` parsing stores the
  presence-only low-list marker and a priority limit defaulting to 1, with
  validation for 0..255. Base-map AI-list selection uses standard precedence
  without the marker and low-list-first precedence with it, falling back
  through the available standard/low and Chrono-updated filenames.
  `.ttl [priority]` values reach scheduled-bus eligibility and constrained
  bus-pool allocation; priority 0 is excluded and lower nonzero priorities
  receive initial pool allocations. The dedicated `OpenBusMapAiSettingsProbe`
  covers both fallback orders, valid/invalid bounds, departure filtering, and
  constrained allocation; the existing map-loader and traffic-runtime probes
  cover the timetable parser and runtime helpers. The native trace establishes
  an ordered scheduled road-vehicle pass and low-list fallback preference, but
  not every Chrono/source-file interaction or exact allocation parity. These
  settings do not govern human population or the separate AI rail follower.
  Route-rule `[trafficdensity]` and unscheduled density remain separate inputs.
- [~] **Complete scheduled bus routes:** complete timetable matches are now
  preferred over partial itinerary matches. Cotterell startup has queued
  endpoint buses for line 12, U28, and one complete U18 route; other trips
  remain partial fallbacks. Departure selection, midnight rollover, and the
  exact decimal-start-hour boundary are regression-tested; the boundary bug
  that could produce a negative due time is fixed. A one-bus live run confirmed
  a line 12 bus departed endpoint spline 14089 at timetable minute 483 once its
  tile was active, its footprint clear, and the camera rotated away, then
  reached the route end after 785.68 m. Progress diagnostics reported each
  100 m through 700 m. Earlier runs confirmed visible endpoints and inactive
  endpoint tiles correctly hold dispatch. Bounded diagnostics report changes
  in camera, clearance, and active-tile blockers, including camera distance.
  A bounded authored-origin search now identifies the longest connected
  timetable prefix and first disconnected checkpoint. Route search can traverse
  intermediate lanes and now consumes repeated consecutive timetable
  checkpoints consistently with the route matcher. A live Cotterell check
  confirms that this recovers the absent spline 10811 by following represented
  checkpoints in order, improving U18/X18 origin coverage from 73 to 110 of 204
  represented checkpoints. It then reaches a genuine lane-graph break between
  spline 14280 and represented spline 14292; neither an intermediary bridge nor
  unconstrained routes connect that pair. The nearest directed lane endpoints
  are 23.99 m apart horizontally and 0.92 m vertically, with heading alignment
  -1.0, so this is not a join-tolerance defect. Startup still finds 3 exact
  routes and 7 partial itinerary fallbacks. These matches start at the
  timetable origin and stop at their connected prefix; do not classify them as
  timetable-faithful or synthesize a disconnected transition. Resolve it
  against valid map lane data before claiming full timetable coverage. When the
  configured bus-pool limit is smaller than the number of matched timetable
  routes, current initialization assigns one bus to routes in parser order
  until the pool is exhausted, so later routes receive no bus. With spare pool
  capacity, additional buses are allocated toward routes with the greatest
  departure count per assigned bus, then each route's departures are
  round-robin partitioned among its buses without duplication. Focused runtime
  probes cover undersized pools, departure-load balancing, routes without
  departures, and unique departure ownership. Validate an intended
  service-priority policy for undersized pools before changing which routes
  receive the initial buses.
- [~] **Complete traffic control:** SCO fixed-cycle signals now initialize from
  the selected map time, derive a zero group cycle from the longest configured
  light schedule, and run native-format conditional stop/jump controls from
  AI, pedestrian, and player requests. Dark phase 12 is permissive. Focused
  probes cover request conditions, jump/rewind behavior, and selected-time
  initialization. Model and scenery-object probes cover `[approachdist]`
  parsing. `OpenBusPlayerSignalApproachProbe` passes parsed SCO signal data
  through production player-request logic and verifies conditional-stop
  behavior at the configured 12.5 m and default 50 m thresholds, including
  boundary, inside, and outside distances. This does not establish native
  stop-line placement or OMSI parity. Tile `[rule]` path/group priorities are
  supported, but no separate sign-object behavior is inferred.
  Equal-priority, uncommitted straight crossings provisionally give precedence
  to the vehicle approaching from the right; after either actor waits 3 seconds,
  the preference yields to the existing tie-breakers. Native behavior for
  turning approaches, stop-line placement, and full OMSI parity remain
  unverified.
- [~] **Improve junction control:** committed junction-path actors clear before
  new approaches; otherwise authored path/group priorities precede wait age,
  with wait aging fairly ordering equal-priority movements except for the
  provisional right-before-left preference at straight crossings. Before
  claiming a junction, a vehicle on a lower-priority approach spline gives way
  to higher-priority traffic only when predicted arrival times overlap at a
  crossing or merge, and releases an unused claim if such traffic appears;
  priority traffic ignores that unused claim. Deadlock exemptions follow
  actual blocker chains instead of bus proximity. Synthetic regressions cover
  separation, progress, junction clearing, priority over wait age, default
  straight-crossing right-of-way, main-road priority at
  T-junctions, unobstructed turn transitions, and approach stop distance.
  Validate native turning/right-of-way behavior and deadlock recovery at
  representative live junctions.
- [ ] **Add advanced vehicle behavior:** implement safe overtaking and lane
  changes, initially limited to verified same-direction adjacent lanes. This is
  currently blocked: route segments expose spline direction, lateral offset,
  and width, but the lane network only joins endpoints and does not identify
  parallel paths as lanes of the same road. The model also has no visibility or
  sight-line data, and although path/group overtaking prohibitions are parsed,
  the driving runtime does not yet resolve and apply them to lane-change
  decisions. Current geometry cannot distinguish an adjacent lane from a side
  road, opposing carriageway, or grade-separated path, so no merge/pass decision
  can be validated. Available decompilation evidence also does not establish
  the native lane-change policy or the runtime consumer and precedence of
  `overtaking_prohib`; parsing the keyword alone is not enough to validate a
  safe pass. Keep current behavior; do not infer opposing-lane passes or add
  lane-change behavior until those semantics are represented and verified.
- [~] Extend swept-footprint handling to articulated vehicles. Player type-1
  physics coupling and scheduled-AI route-following rear sections are active,
  and AI collision sweeps/spawn clearance test both body OBBs along the route.
  Following gaps use the composite longitudinal extent, while junction
  occupancy and reservation conflicts include both sections and remain active
  until the rear clears. The AI trailer remains a kinematic route-based
  approximation; live-map validation and native OMSI parity remain open.
- [~] **Render configured human models:** pedestrians now render the configured
  `.hum` first-LOD meshes instead of primitive proxies. `.hum`/model CFG
  parsing, mesh parsing, and texture decoding are asynchronous; Diligent Vulkan uploads
  remain on the render thread. Pedestrian skinning uses an approximate gait.
  AI road vehicles render their configured `drivers.txt` `.hum` model, seated
  at `drivpos` and included in the existing human scene and shadow passes.
  Driver posture/animation is an OpenBus approximation; native parity and
  live-map visual validation remain open.
- [~] **Use remaining `.hum` behavior:** links and walk parameters drive the
  approximate gait, seated passenger mass affects player-bus physics, and
  `[seatheight]` now applies an inverse vertical correction during the seated
  transition (lower values raise the passenger). Voice behavior and native
  visual parity remain incomplete; verify human-path field meanings, route
  continuity, density behavior, and placement on representative maps.
- [~] **Define contact policy:** use avoidance-only interaction so AI and human
  traffic remain independent of player-triggered state changes. The player bus
  or on-foot pose is copied into traffic-worker obstacle snapshots; workers
  return motion/pose results, and AI vehicles are kinematic actors rather than
  ODE bodies. This supports avoidance without collision-triggered schedule,
  lifecycle, or script-state mutation; it does not provide physical player-to-AI
  collision response. The local decompilation documents an installed DBC
  Chicago car configuration referencing `collision_horn.osc`, whose sample
  contains `{trigger:collision}`; it does not establish that the script executes
  or how native contact changes AI state. OpenBus policy is explicit, but native
  contact parity remains unverified. The map-traffic runtime and deterministic
  worker-replay probes pass; they cover obstacle clearance and value-snapshot
  updates, not native physical contact.
- [~] **Validate end-to-end behavior:** exercise live maps and in-game visuals
  for spawning, junctions, signals, pedestrian interactions, population
  transitions, and scheduled dispatch. A current Windows build loaded Cotterell
  with MAN DL05 at 2026-06-15 07:30; it reached `capture_ready` with no runtime
  error and produced the standard views plus driver view. Live traffic count
  increased from 0 at scenario-ready to 116 after 3.5 simulation seconds and
  217 after 63.17 seconds; 11 passenger routes and 196 waiting passengers were
  reported. No HOF was selected, so timetable counts were zero and scheduled
  dispatch was not exercised. The captured front view places the camera high
  enough to expose much of the roof and the dashboard is dark; without a matched
  OMSI capture these are observations, not confirmed parity defects. Junction,
  signal, pedestrian interaction, HOF dispatch, and native visual parity checks
  remain open. A second current-build run loaded Berlin-Spandau with
  `Spandau 94.hof` on 1994-06-15 at noon: 129 passenger routes, 4 lines, 6
  courses, and 1,037 trips. Traffic increased from 0 at ready to 134 after
  63.88 simulation seconds, with 900 waiting passengers. The capture manifest
  records 76.13 simulation seconds and no runtime error. No timetable line was
  selected, so scheduled dispatch was not verified or inferred from traffic
  counts. A 2026-12-16 repeat captured Berlin-Spandau at ready/4.20/60.08
  simulation seconds with 0/48/66 traffic vehicles and Cotterell at
  ready/4.25/60.42 seconds with 0/74/77 vehicles. All six manifests reached
  capture-ready with no runtime error. The API did not expose explicit
  individual despawns, dispatch events, live signal/junction phases, or
  pedestrian interactions in these runs; those behaviors remain open. Details:
  `captures/OB-C1-TRAFFIC-LIVE-EVIDENCE-20261216/runtime-report.md`.

- [~] `[description]` is shown for the selected map in a bounded, scrollable
  setup-menu panel; multiline text continues to use the parser's retained
  contents. `OpenBusMapConfigProbe` covers absent, explicitly empty,
  single-line, and multiline descriptions, including a blank line, and checks
  that an unterminated description reports an error. Build and CTest pass, but
  setup-menu captures are still needed to verify visual readability, wrapping,
  and selection stability with installed maps.
- [~] Implement or explicitly scope out the remaining runtime effects of
  retained `global.cfg` settings: `[NextIDCode]`,
  `[worldcoordinates]`, `[dynhelperactive]`, `[realrail]`, `[LHT]` beyond its
  current use for actor lane offsets and passenger-side placement,
  `[backgroundimage]`, `[mapcam]`, `[moneysystem]`, `[ticketpack]`,
  `[repair_time_min]`, `[years]`, `[realyearoffset]`, `[standarddepot]`,
  `[addseason]`, `[trafficdensity_road]`, and `[trafficdensity_passenger]` beyond
  the provisional population-target scaling described in the compatibility
  findings. Automatic player HOF selection now prefers a usable installed HOF
  matching `[standarddepot]`; duplicate names prefer a unique selected-bus HOF
  or route match, and missing/ambiguous names warn before the existing
  automatic matching fallback. Explicit manual and no-HOF choices are
  unchanged. `[AIPassFactor]` is now parsed and applied as a percentage to the
  global passenger curve, including maximum-pool reservation; the maximum-pool
  calculation now lives in the map module and `OpenBusMapConfigProbe` covers
  factor scaling and the missing-schedule fallback. Its group/state factors
  and seat-reservation behavior remain incomplete. Match road and passenger
  curve validation/endpoints and missing-data behavior to OMSI, and establish
  the complete actor lifecycle.
- [~] Spline `skewStart`/`skewEnd` fields now drive a provisional longitudinal
  shear in rendered/collision road geometry. Verify the assumed units and
  formula against OMSI before treating it as compatible. `.sli`
  `[halfcantwidth]` now overrides the fallback width derived from valid
  `[heightprofile]` lateral extents for cant clamping; native visual parity and
  full authored height-profile behavior remain unresolved. The Cotterell log
  reports 951 profile strips with fewer than two points (including
  `pavement_a.sli`). Two currently installed `pavement_a.sli` copies each parse
  as two renderable strips with two points apiece and no invalid texture
  indices. This does not
  reproduce the retained log or identify its exact source asset/version; rerun
  a representative map and investigate any remaining short strips. A bounded,
  stationary Cotterell/MAN DL05 replay indexed 27 tiles and reported no short
  profile-strip warning after 31.43 simulation seconds. It did not establish
  that all tiles' road geometry was prepared; the earlier 951-strip report
  remains unexplained. The log also identified 13 unsupported spline
  `[nightmapmode]` warnings across 13 files; native semantics are not inferred.
  Details: `captures/OB-C2-SPLINE-PROFILES-20261216/runtime-report.md`.
  Native `.sli` parser inspection now shows `[path_2]` shares five numeric
  fields with `[path]` and adds a sixth float. The loader retains complete,
  malformed, and truncated six-field records separately and keeps them
  explicitly unsupported. Native path-transform code uses the sixth field
  for a Z-rotation, but complete orientation and mirroring effects are not
  established, so the records do not enter the traffic graph. Supported paths
  retain their authored indices across extended paths; spline and scene-loader
  probes cover mixed ordering and a rule targeting a subsequent rail path.
  Complete ordinary `[path]` records stop at the five fields read by the native
  parser, so following descriptive labels no longer invalidate them. Probes
  exercise those labels and preserve the existing short-record fallback; native
  behavior for malformed and truncated paths remains unverified.
- [~] `[water]` tile quads are decoded, validated, rendered, and covered by
  `OpenBusMapWaterGeometryProbe`; map-local water textures are used when
  available. OMSI water shading/animation parity and water collision remain
  incomplete. `[variable_terrain]`, `[variable_terrainlightmap]`, and
  `[spline_terrain_align_2]` remain unsupported; `[rule]` and `[kill_rule]`
  have partial traffic-rule support.
  Static `.map.LM.bmp` sidecars now render as terrain nightmaps using full-tile
  UVs; native semantics and representative visual parity remain open. Decode/
  render `.map.terrain_0.rdy` adjunct data where applicable. The Cotterell run
  skipped 27 variable-terrain tiles, 27
  variable-terrain-lightmap tiles, 2,212 `[rule]` records, and 1 `[kill_rule]`.
- [~] Resolve Chrono map variants: date-selected tile overlays merge with the
  base tile in deterministic config-path order, allowing later active events
  to update/delete earlier additions. `[selobject]` delete/type/relabel
  operations apply to scenery, attachments, and spline attachments.
  `[selspline]` can change a spline type and append `[rule]`/`[kill_rule]`
  overrides. Isolated spline deletion is supported and shifts remaining
  attachment indexes; linked or attached splines are preserved with a
  diagnostic. Cross-tile references and native event precedence still need
  validation against OMSI. The focused `OpenBusMapChronoTileProbe` and
  `OpenBusMapChronoTimetableProbe` both pass.
- [~] A repeatable audit reproduced the 7 Cotterell attachments with no local
  placement. All are regular attachments with valid transforms, in-range local
  spline indexes, and valid owner geometry; none is blocked by a repeater
  master or ambiguous owner ID. Six request distances beyond their owner's
  segment without a forward link, while one falls before its owner's stored
  chain offset without a previous link. This points to a source placement/link
  mismatch under OpenBus's current chain-distance interpretation. One owner
  (`11651`) has a uniquely aligned continuation (`15408`): endpoint geometry
  and chain offsets match within micrometres, and all three missing distances
  fall on that continuation, but both reciprocal link IDs are zero. Ghidra
  confirms the attachment parser and separate spline/object refresh paths, but
  does not establish whether OMSI infers this continuation when links are
  absent. The other four rows have no verified compatible continuation. Do
  not add a runtime fallback until native placement behavior is established.
  Run `OpenBusMapConfigProbe --audit-spline-attachments <map-directory>` to
  repeat the audit. Unique reciprocal spline chains now resolve across tile
  boundaries for ordinary attachment rows.
- [~] Nonzero-LOD scenery parts now render using the vehicle renderer's existing
  threshold-to-distance mapping. Validate distance transitions and visual
  parity with representative installed scenery; 9 parts were skipped in the
  Cotterell run, including Streetobjects_RUE light models.
- [~] An empty-name/empty-path texture request is now treated as an
  intentionally untextured batch instead of a decode failure, and decode
  failures include the source mesh path. The parked Opel Manta DDS remains
  unverified because its model asset is not present in this checkout.

- [x] Add targeted, repeatable in-context screenshot evidence for curved-road
  geometry, raised sidewalks, curb transitions, lane markings, texture phase,
  and a linked two-tile seam. `OpenBusMapRoadRenderingScreenshotProbe`
  regenerates `Docs/MapRenderingEvidence/MapRoadLinkedBoundary.png`; the
  screenshot plan records the command and limits of this controlled fixture.
- [~] Load static text, binary, and MSZIP-compressed scenery `.x` meshes with
  frame transforms, triangulation, normals, UVs, and inline materials.
  Skinning/animation and named external materials remain unsupported. Tree SCO
  previews still use crossed textured planes rather than their editor/helper
  mesh.
- [~] Read road cross-sections from `.sli` files (`[texture]`, `[profile]`,
  `[profilepnt]`), retain the four raw/numeric fields of `[heightprofile]`, and
  match directives case-insensitively while preserving payload case and
  skipping disabled blocks, as in the shared CFG reader. A profile probe
  covers mixed-case tags, textures, road geometry, paths, and disabled records.
  Malformed points and profile indices now produce line-numbered diagnostics
  rather than being silently dropped; recovery and logging have focused probes.
  A stationary Cotterell replay did not reproduce the earlier aggregate
  skipped-strip warning, but did not exercise every tile's road geometry.
  Retain `[nocollision]` to exclude marked profiles from road collision while
  preserving their render geometry; native OMSI profile semantics are still
  unverified. Apply explicit `[halfcantwidth]` to cant clamping as well. Spline
  cant is provisionally interpolated as percentage crossfall in shared
  render/collision geometry;
  precedence and sign/unit parity need OMSI visual confirmation. Full authored
  height-profile, texture/material, and marking behavior and representative
  visual evidence remain incomplete. Road UV V includes a valid parsed v11+
  spline chain offset; continuity and OMSI
  parity still need validation against installed linked spline assets.
  Road collision now looks beside every referenced profile texture for the
  appended `.surf` companion (for example, `White.dds.surf`), decodes bitmap
  red-channel height data, and applies the provisional -2 cm to +2 cm range
  through UV-based collision subdivision. A generated black/white marking
  fixture verifies depression, elevation, and collision tessellation; native
  asset orientation, scale, filtering, and OMSI suspension parity remain to
  validate. Uniform-red `.surf` maps on affine road quads now retain the
  original road triangles with the same height offset rather than subdividing.
  A focused probe checks the reduced count and preserves subdivision on curved
  quads. Dense tile collision is split into multiple meshes instead of silently
  dropping later road sections at one million vertices; a generated tile
  exceeding that limit checks that all seven sections remain. A moving-wheel
  probe stays supported on synthetic flat and rough 0.125 m triangle grids
  without a fallback ground plane, including a 60 Hz regression measuring
  penetration and wheel motion throughout acceleration to above 40 km/h.
  Wheel contacts now select the deepest eight from up to 32 collision
  candidates per static mesh; the earlier speed-gated ray/force recovery was
  removed because it left substantial low-speed penetration. HK West Kowloon
  tiles (7,5) and (8,5) still
  contain 333,436 and 194,700 road triangles, mostly nonuniform `.surf`
  subdivisions, and had no sections skipped in those samples. The user
  confirmed that selecting deeper wheel contacts resolves the reported
  installed-map fall-through and bounce. Safe reduction of nonuniform height
  maps remains unverified. The `C` collision wireframe outlines
  `.surf`-mapped road triangles in cyan for visual inspection and shows dynamic
  `[crashmode_pole]` capsules,
  turning red while in contact. Pole radii are capped to keep collision close
  to the post shaft. `.cfg` surface behavior and material/friction semantics
  are not implemented.
- [~] Ordinary object rotation and same-tile spline attachment/repeater
  placement have runtime paths and parser/placement probes. A deterministic
  probe covers ordinary object x/y/z order, tile-origin translation, rotation
  retention, and relative/absolute terrain height; add visual transform
  regression evidence against installed map assets. Finish cross-tile chains
  and repeater-master resolution. Terrain-normal sampling/alignment and
  `[attachObj]` composition have deterministic placement probes; verify both
  visually against OMSI. `[attachObj]` label counts remain opaque and its
  optional tail is preserved independently of the count.
- [~] Stream ODE trimeshes for supported `.sli` strips and authored SCO/model
  `[collision_mesh]` O3Ds, including junctions, with terrain in a nearby tile
  neighborhood. Builder and simulation probes cover selected-tile construction,
  O3D placement/winding, `[nocollision]`, and add/remove resource ownership;
  validate contact while crossing representative installed tile seams and tune
  duplicate contacts where road strips overlap terrain. Supported scenery
  `[boundingbox]` fallback is probed; finite zero-size scenery-model bounds
  are now accepted and covered by parser and collision-builder regressions.
  Zero-size boxes fall back to usable first-LOD O3D geometry, while bus-model
  bounds remain strictly positive. Native collision parity and non-O3D
  collision formats remain unverified or unsupported.
- [~] Extend the per-placement scenery `init`/`frame` and `[visible]` path with
  script-driven animations, dynamic material changes, sound dispatch, and
  mouse events after those runtime semantics are verified. `[varparent]`
  script-variable inheritance remains distinct and unsupported.
- [~] Decode `.map.water` sidecars into per-surface four-height records and
  validate corner ordering and textured water rendering. Remaining native water
  animation/shading, per-tile texture semantics, seasonal ground textures,
  native map-lightmap semantics, and Chrono spline-selector/rule semantics need
  work. Chrono object selector
  delete/type/relabel operations and additive tile records are active; native
  precedence and visual parity remain unverified.
### Map asset validation and baking

- [~] Validate surface-model vertical placement without launching the game.
  `OpenBusMapModelPositionCheck` scans every map directory beneath the OMSI
  root (or one selected map), compares decoded first-LOD O3D vertices with
  terrain and nearby authored spline heights, and reports spline-aligned
  surfaces separately from potential floating/buried candidates. The completed
  48-map scan checked 69,832 surface placements; 40,384 were spline-aligned,
  27,700 terrain-aligned, 1,223 remain potentially floating, and 62 potentially
  buried. Twenty-four maps had incomplete positioning inputs. Before the
  compatibility rule, Berlin-Spandau had 155 floating candidates: 154
  placements across 85 `Kreuz_MC` SCOs
  and one `Omnibushof` placement. All 86 candidate SCOs have `[surface]` but no
  `[absheight]`; their authored Z often matches terrain height, yielding about
  32–33 m clearance after terrain-relative placement. Ghidra tracing of the
  installed OMSI binary confirms that absent `[absheight]` triggers a native
  terrain query/vertical adjustment in tile placement and refresh. OpenBus uses a terrain-grid sampler rather than the
  native terrain-intersection path, so numerical parity is not proven. A
  runtime behavior now uses a surface-height compatibility rule by default;
  set `OPENBUS_MAP_SURFACE_HEIGHT_FALLBACK=0` to restore the legacy behavior.
  For `[surface]` placements only, it interprets authored Z as absolute when
  it matches sampled terrain within 5 cm and terrain magnitude exceeds 1 m.
  Explicit `[absheight]` remains authoritative. The supplied report matches
  146 Berlin placements and 226 placements across 15 maps; 145 Berlin cases
  are spline-proximate under the alternative height, but only 134 have mesh
  clearance within 0.5 m of terrain. With the fallback disabled, a fresh
  48-map run exactly reproduced the baseline. With it enabled, Berlin changed from
  155 to 11 potentially floating, 46 to 59 spline-aligned, and 45 to 177
  terrain-aligned placements. Across maps, potentially floating changed from 1,223
  to 1,024, buried from 62 to 47, spline-aligned from 40,384 to 40,403, and
  terrain-aligned from 27,700 to 27,898. The user reports the Berlin junctions
  are visually resolved; the checker still has remaining candidates, and
  Vienna_2005_Line_24A lacks `[map]` tile records. Other-map visual validation
  and `[terrainhole]` behavior remain unresolved; the environment override
  allows reverting to legacy placement if a regression is found.
  A bounded Bad Karlstein comparison (OMSI 2.2.032, 69 tiles, 213 surface
  placements) changed one terrain-relief-crossing case to aligned when the
  fallback was enabled. Potentially floating (7), buried (0), spline-aligned
  (172), and incomplete terrain-hole (1) counts were unchanged; both runs
  exited 1 because warnings/incomplete checks remain. This does not establish
  native terrain-intersection or `[terrainhole]` parity.
- [~] Add reusable dependency validation before baking. The experimental
  `OpenBusMapAssetCheck` reports missing base-map tiles, terrain and water
  sidecars, placed SCOs,
  splines and spline textures, ground textures, environment sky and cloud
  textures, AI vehicles, humans and drivers.
  Spline collision height-map `.surf` companions use the runtime's search
  precedence, enter the source inventory when present, and are decoded with
  the runtime image loader; malformed images and access errors are findings.
  Absent companions remain optional. The validation probe covers precedence,
  invalid images, optional absence, and discovery on a later scan.
  It follows supported scenery, vehicle and human model CFGs to their meshes,
  scenery/human CFG and supported mesh-embedded material textures; scenery
  material and embedded mesh textures are decoded after path resolution. OBJ material
  libraries, configured vehicle resources, scripts, variable lists and constant
  files, vehicle `[sound]` and `[loopsound]` audio references, and passenger
  `[stepsoundpack]` WAV references under `Sounds/Passengers`, passenger-path
  parser errors, and vehicle number/registration resources; vehicle and
  scenery-object `[passengercabin]` configuration
  references and parser errors; referenced audio is
  decoded by the runtime WAV loader without converting scripts. Coupled-vehicle
  references are followed with cycle protection, independently of the incomplete
  articulated runtime. Existing base terrain and water sidecars are parsed,
  with referenced non-regular paths distinguished from missing sidecars.
  Non-regular ground-texture sidecars and malformed suffixes for listed base
  and Chrono tiles are reported without entering the source inventory; an existing
  non-directory `texture/map` path is reported while an absent optional
  directory remains valid. Configured
  ticket-pack and currency files, including every discovered Chrono scenario's
  ticket-pack and currency overrides, and authored coin and bill model files
  and their supported embedded material textures. Map-local water textures are
  decoded when a base or Chrono water sidecar is inventoried; absent optional
  water textures remain optional.
  Authored scenery and vehicle collision meshes, including vehicle bundle
  entries, are checked for usable triangles using their respective runtime rules.
  Configured vehicle auxiliary maps and file-backed free-texture defaults for
  resolved meshes are checked using a fresh renderer-compatible resolver;
  generated textures are excluded and access failures are reported.
  Used embedded vehicle mesh textures now resolve through the matching
  material-state override when present and are checked even in models with CTC
  mappings; generated script/text textures remain excluded. A regression checks
  a missing CTC default texture and confirms a later scan recognizes it after
  the file is added. Repaint replacement textures continue to be checked
  against declared slots.
  Base-tile car-park markers resolve their selected lists and validate all listed
  scenery objects, including their transitive dependencies.
  Chrono scenario tiles matching listed base tiles are also checked independently
  for added and replaced placements, changed car-park selections, and existing
  terrain and water sidecars, using the runtime overlay parser. This includes
  inactive and invalid-date scenarios. Valid scenario date transitions are also
  sampled to check distinct date-selected tile combinations and selectors targeting
  earlier overlays; configuration/discovery failures explicitly skip those checks.
  Chrono timetable overlays are also parsed at each valid scenario date transition,
  with distinct parser diagnostics reported. Station-based passenger trips remain
  available when optional route display metadata is absent; existing `.ttp` files
  without supported route data are distinguished from missing trip files.
  Unhandled ticket-pack and currency sections are reported as unsupported.
  Supported authored `.ttr` track-entry IDs, including date-selected Chrono
  timetable routes, are checked against the union of IDs on parsed spline and
  object placements in scanned base tiles and independent Chrono variants;
  this does not verify track type, tile-specific, or date-specific presence.
  Unhandled section headers in parsed `.ttp`, `.ttr`, `.ttl`, `Busstops.cfg`,
  and `StnLinks.cfg` timetable files are reported as unsupported rather than
  being silently skipped. Sound `[pnt]` volume-curve records, already parsed
  by the vehicle sound runtime, are no longer misreported as unsupported by
  the map dependency audit; the focused validation probe covers the regression.
  A fresh Baumgarten scan dropped from 2,223 findings to 504 after this fix,
  but remains explicitly incomplete with 216 unsupported-section findings.
  A focused Berlin-Gatow scan checked 206 tiles and reported 4,756 findings,
  including 3,663 missing placed-object references and 474 unsupported
  sections; it is also incomplete and does not establish runtime readiness.
  A Bad Karlstein scan checked 69 tiles and reported 1,376 findings; 802
  `[collision]` diagnostics came from 401 SCOs and are surfaced by both the
  SCO and inline model parsers. The tag is not in the checked SCO format
  reference and remains documented as unresolved rather than guessed.
  A 2026-12-14 rerun against OMSI Steam app build 26942573 reproduced the
  69-tile, 1,376-finding incomplete result (exit 1). It scanned four independent
  Chrono tile variants and one date-selected timetable state for
  `Wanderbus_1979` (1979-04-01 through 1979-10-31). The valid transition confirms
  Chrono coverage for this audit, but unresolved findings still block bake
  readiness.
  Base AI lists and discovered `ailists_#upd.cfg` files have supported `.bus`
  and `.ovh` references checked in `[ailist]`, `[aigroup_2]`, and
  `[aigroup_depot_typgroup_*]` records. Base `.zug` consists in `[ailist]` and
  `[aigroup_2]`, plus Chrono `.zug` consists in `[ailist]` and `[aigroup_2]`,
  are read for
  their `.bus` and `.ovh` entries, conservatively across all scenarios.
  Unhandled section headers in parsed train consists are reported as unsupported.
  Unhandled section headers in HOF files matched to AI group/depot associations
  are also reported as unsupported. HOF- and CTI-suffixed paths that are not
  regular files are reported during linked-vehicle side-file discovery.
  Base `[aigroup_2]` optional HOF names and `[aigroup_depot]` HOF names, plus
  Chrono `[aigroup_2]` and `[aigroup_depot]` update associations, are matched
  against HOFs discoverable for each linked bus type. Chrono matches are not
  date-filtered.
  Chrono scenario-local `humans.txt` and `drivers.txt` files are checked when
  present, and non-comment lines that are not `.hum` paths are reported as
  unsupported; explicit `.hum` paths in `humans_#upd.cfg` and `drivers_#upd.cfg`
  are also checked, though those update formats remain unsupported. A targeted
  search found no matching installed-map examples or OMSI decomp notes, so the
  update operation semantics remain blocked rather than inferred from the
  filenames. Recognized
  Chrono tile, config, human/driver list and update paths, and timetable source
  paths that exist but are not regular files are reported explicitly.
  At the end of validation, otherwise-uninventoried regular files beneath the
  map root and each discovered Chrono scenario directory are inventoried and
  reported as unsupported rather than being silently ignored. Directory
  symlinks are not followed. This conservative file inventory does not decode
  opaque payloads or close dependencies hidden inside them.
  Matching Chrono tile scenarios also resolve their own selected car-park lists
  and their transitive scenery dependencies before falling back to base lists.
  Configured Chrono scenarios without a matching tile overlay also check
  scenario-specific list indices used by base-map car-park markers.
  This reflects OpenBus parser behavior, not verified OMSI Chrono parity.
  Absolute paths in the second `[backgroundimage]` field are now checked,
  decoded, and inventoried as image dependencies; the focused probe covers an
  absolute existing path, a missing path, and a relative path that remains
  unresolved. Installed examples use absolute paths, so unavailable
  author-machine images are reported as missing. The DBC_Map scan reported
  `C:\m-r-software\Omsi\maps\DBC\map_c.jpg` missing; the referenced file is
  absent at that path. The checker remains incomplete and cannot certify bake
  readiness. Other field meanings and
  background-image rendering remain unresolved.
  Reports explicitly remain
  incomplete: validate runtime-selected texture variants, references in
  unsupported sound directives beyond vehicle `[sound]`/`[loopsound]` and passenger
  `[stepsoundpack]`; unknown sound-config keywords are reported, but any asset
  references in their opaque payloads remain unchecked. Also incomplete are
  other transitive dependencies, all Chrono
  timetable formats, `chrono_#upd.cfg` contents, date-filtered Chrono traffic
  updates and human/driver update semantics beyond explicit `.hum` paths, plus
  formats not represented by existing parsers. A targeted search found no
  installed-map `chrono_*upd.cfg` examples or local/external decomp notes
  establishing their update operations, and no Ghidra instance is currently
  running; keep those semantics blocked rather than inferring them from the
  filenames. Report parse and access failures without treating them as a clean
  scan; referenced
  directories are distinguished from missing files, and invalid or inaccessible
  timetable-source directories are reported explicitly. The CLI now
  includes finding counts by category. The startup map-selection screen now
  provides an in-game scan window and distinguishes unsupported sections
  retained from `global.cfg`, environment configs, base tiles, Chrono tile
  overlays, `Chrono.cfg`, base/Chrono AI lists, train consists, matched HOFs, scenery-object, model, vehicle,
  human, spline-profile, and timetable configs from missing assets. The in-game
  window reports phase progress and now supports cancellation from the scan
  window or when it is closed. Cancellation is checked between validation
  checkpoints and base-tile placement/spline checks, and while walking model
  parts, materials, and collision meshes for base-tile scenery, human, and
  vehicle dependencies. Chrono traversal retains its phase checkpoints. The
  scan returns a partial report explicitly marked cancelled; probe coverage
  includes immediate, mid-scan, and nested-model cancellation while preserving
  dependencies collected so far.
  Individual parsers, mesh decoders, and car-park list reads remain
  non-interruptible, and bake-operation progress remains future work.
- [~] The vehicle renderer's texture lookup is available as a reusable resolver;
  each resolver owns its caches so a new validation scan can see newly installed
  files. Primary base textures are checked by matching used mesh materials to
  model-config states, with auxiliary and authored texture-change items checked
  as well. Generated script/text textures are excluded. Discovered CTI
  replacement textures are checked for slots declared by each model's CTC
  configuration. Resolved file-backed vehicle textures and declared-slot CTI
  replacements are decoded with the runtime image loader; runtime appearance
  selection and season selection remain future work, but discovered seasonal
  scenery texture variants are inventoried and decoded.
- [~] One installed Cotterell scan visited 27 base tiles. Text/script texture
  placeholders initially produced false missing-texture findings; those slots
  are now excluded and covered by the validation probe. The latest run reports
  9 distinct findings: two model bounding-box diagnostics, three scenery
  texture references, two sound references, one uncertain blank sound filename,
  and one missing declared-slot CTI replacement texture. Bare train-consist
  filenames now resolve from the OMSI `Trains` directory as well as the OMSI
  root; Cotterell's `kesselwagen.zug` and its nested vehicle are validated. An
  empty optional `[matl_transmap]` no longer consumes following descriptive
  text as a texture filename. A decorative separator after ticket-pack
  properties is also ignored and regression-tested. Filesystem follow-up
  confirmed the reported textures and sounds are absent at their referenced
  paths; one `Cabdoor_shut.wav` exists only in a nested directory, not beside
  the config's bare reference. The two bounding-box diagnostics come from zero
  Y extents; retain them pending confirmation of OMSI's handling of degenerate
  boxes. The blank sound remains explicitly uncertain. Validate other
  representative maps before treating the scan as comprehensive.
- [~] A Berlin-Spandau scan visited 329 base tiles, 253 independent Chrono tile
  variants and 142 date-selected combined variants. CTI repaint discovery now
  handles both UTF-8 paths and legacy Windows active-code-page text, and applies
  the runtime image-format fallback when a CTI texture's extension differs from
  its installed sibling. The scan reports no repaint-discovery conversion
  errors and three missing declared-slot repaint textures. Chrono timetable
  parsing now retains station-based trips with absent optional route metadata
  and distinguishes existing unsupported `.ttp` files from missing trips.
  Fully authored station routes now bypass unnecessary Busstops/StnLinks
  matching, while duplicate station links resolve only when their complete
  track-entry paths are identical. The   latest scan reports no missing-trip or stop/link findings, six existing
  stationless `.ttp` files that remain unsupported, and one inactive scenario
  without a mandatory `[startdate]`; it reports 2,115 findings total, down from
  2,160. The scan is still explicitly incomplete and cannot certify bake
  readiness.
- [~] Synthetic probes cover complete, missing, malformed, case-variant and
  Unicode asset paths, including legacy Windows-code-page CTC template and
  replacement names; the map loader probe also covers a Unicode map directory.
  A Grundorf scan exposed valid `[pathpnt]` indices with trailing labels such as
  `0 (Tür VV)` being rejected as malformed. The vehicle path parser now reads
  the leading integer and the vehicle-config probe covers a labeled index; the
  19-tile scan initially fell from 35 findings to 24 and no longer reports
  malformed path   points. Both Grundorf and Bad Karlstein then exposed false
  currency warnings from brace-enclosed documentation examples in OMSI's
  `DM.cfg`; the parser now skips only paired template placeholders. The map
  config probe exposed stop-link diagnostics for an unscheduled authored
  timetable; resolution now runs only when a timetable has departures, while
  scheduled unresolved stops remain diagnosed. A scheduled Grundorf rail trip
  also exposed an empty display line name preventing its valid authored
  station/TTR route from loading; trip names and destinations now suffice, and
  the `.ttr` path is retained. Bad Karlstein then exposed a rail trip with no
  destination text but a valid authored station/TTR path; it now loads with the
  trip key as its display destination rather than triggering bus-stop matching.
  The focused config and asset-validation probes
  pass. A fresh installed-root scan of Grundorf with the current checker
  scanned 19 tiles, one independent Chrono tile variant, and one date-selected
  timetable state; it reported 162 findings, including 19 vehicle-texture
  findings. The checker remains explicitly incomplete; this result is not
  directly comparable to earlier, narrower Grundorf scan counts. Earlier
  Berlin-Spandau and Bad Karlstein scans reported 2,115 and 160 findings
  respectively, including three unresolved authored `.ttr` track entry IDs
  for Bad Karlstein. BOM-less text now preserves valid UTF-8
  and decodes invalid UTF-8 through the Windows active code page before
  timetable matching; this clears all 23 missing-trip warnings there. Five
  existing `.ttp` files remain unsupported because they contain no
  `[station]` or `[station_typ2]` records; the scheduled rail trip no longer
  produces a bus stop-link warning. The first authored `.ttr` scan showed that
  rail track-entry IDs may refer to `[object]` placements as well as `[spline]`
  placements. Checking both kinds removed 72 apparent findings from
  Berlin-Spandau and three from Bad Karlstein. Three Bad Karlstein `.ttr` IDs
  remain unresolved against parsed tile placements; each finding now includes
  the `.ttr` line number for follow-up.
  The map-config probe covers a
  legacy-code-page trip reference matching a Unicode `.ttp` filename while
  retaining UTF-8 inputs, and a scheduled authored route with an empty
  destination and valid `.ttr`. A malformed non-template currency entry remains
  covered by the map-config probe. Berlin-Gatow also ran as an additional
  sample with 3,894 findings,
  mostly object and spline references that still need separate triage. Continue
  validating maps against actual loader resolution behavior, define which
  optional assets are warnings and make completeness explicit; never permit a
  partial check to certify a map as ready for baking.
- [~] Define the version-1 seekable archive container and add a tested reader
  and writer for indexed manifest, map-wide-index, shared-asset, and tile-data
  chunks. The format validates bounds and CRC-32 checksums; tested payload
  codecs now cover manifests and deterministic map-wide tile indexes that map
  signed coordinates to tile-data chunk keys, and an archive-level reader
  validates the index and its referenced tile-chunk identities. The manifest
  fingerprints explicitly supplied source files with SHA-256 and compares
  dependency/settings changes. The archive writer can append chunks and copy
  stream payloads with bounded memory, then atomically publish a finished
  archive. Dependency-key generation accepts case-variant Windows path aliases
  and retains stable rooted keys; manifest validation also rejects dependency
  keys that collide after Windows path/case normalization. The manifest probe
  covers both contracts. The asset validator also exposes a
  deduplicated but explicitly incomplete inventory of map inputs and resolved
  assets, and these paths can now be mapped to stable rooted manifest keys.
  Tile and Chrono source files remain in the inventory even when their
  contents fail parsing.
  Base-tile and Chrono `.map.LM.bmp` images and numeric-suffix DDS sidecars
  that resolve to configured non-base ground-texture layers are decoded with
  the runtime image loader; sidecars with invalid layer suffixes are reported.
  Referenced ground,
  sky, cloud, and spline-profile textures are also decoded after path
  resolution, including the spline subdirectory texture fallback.
  Existing tile `.prt` sidecars are also inventoried and reported as
  unsupported because their format and runtime role are not established.
  The documented `timeline.prt.cfg`, `laststn.osn`, `laststn.osn.owt`, and
  `laststn.osn_*.dds` map-root companions are likewise inventoried and reported
  as unsupported rather than being silently omitted. The same applies to
  `signalroutes.cfg`, `registrations.txt`, and non-runtime holiday companions
  such as `Holidays_2025.txt`. The canonical `Holidays.txt` is inventoried and
  validated with the runtime holiday parser; parser warnings are included in
  the report. Range-based holiday density behavior remains explicitly
  unverified.
  Scanned vehicle appearance and depot side files are included so additions and
  removals are visible, but no complete map dependency set feeds a builder yet.
  Date-gated `.ocu` files under `car_use` are now inventoried and checked for
  their decomp-confirmed `[valid]` date prefix and `[line]` field; tour/type
  payloads remain unsupported and no runtime car-use selection is claimed.
  A Berlin-Spandau asset audit recognized all nine `.ocu` files and reduced
  unclassified map-root findings from 28 to 19 while keeping OCU behavior
  explicitly unsupported.
  Map-description `.dsc` files are now inventoried and structurally recognize
  the observed `[name]`/`[friendlyname]`, `[description]`, and `[end]` sections;
  BOM-marked UTF-16LE and UTF-16BE input is decoded before line parsing, based
  on installed Hungarian `.dsc` files; invalid UTF-16 is reported explicitly.
  No native semantics are claimed because corresponding decompilation evidence
  is unavailable. The Berlin-Spandau audit scanned 558 descriptions across 329
  base and 253 Chrono tiles, reporting no map-description parser findings and
  125 unsupported runtime-description findings after empty `[description]`
  bodies with `[end]` were no longer treated as malformed. The scan remains
  incomplete (`complete=false`) with 6,590 findings overall.
  A second audit of Grundorf exercised its 10 descriptions across 19 base and
  one Chrono tile. After UTF-16 decoding, it reports no map-description parser
  findings, 10 unsupported runtime-description findings, and 162 total
  findings; the scan remains incomplete. Bad Karlstein contains no `.dsc`
  files and did not add description-parser coverage. Unknown sections stay
  explicitly unsupported. The synthetic probe covers both name tags, multiline
  descriptions, missing/empty sections, stray text, UTF-16 byte orders,
  supplementary characters, malformed encoding, and continued unsupported
  status for unverified runtime effects.
  Complete dependency discovery, map-data serialization, compression, and
  runtime integration are still missing.
  Next, complete and verify the source dependency closure before implementing
  the builder and stale-cache fallback behavior; preserve the original
  map-loading path.
- [ ] Bake static indexes and geometry incrementally, preserve dynamic/chrono
  semantics, and stream chunks without loading the entire map. Benchmark cold
  and warm loading, streaming stalls, disk/memory use and visual/collision parity.
  Profile transparent passes separately: camera-dependent sorting and blending
  cannot generally be baked into one fixed draw order.

- [~] Map loading is being moved to background preparation with main-thread
  publication. Map-wide tile/traffic indexing now runs on the asset worker pool;
  map startup waits for that phase and for the initial active window. Newly
  activated tiles submit `.map` parsing, terrain-file parsing, and terrain mesh
  vertex/index construction to workers; decoded results are published and
  uploaded on the renderer thread, keeping Diligent Vulkan operations on the
  context-owning thread. The old active window remains visible until the new
  window is ready, and at most one terrain tile and one scene tile are published
  per frame. The start menu now submits the initial active window's tile,
  terrain, scenery, and road preparation to asset workers, publishes prepared
  resources on the renderer thread, and stays open until the spawn window is
  ready; gameplay then keeps later tile requests asynchronous. Initial startup
  preparation failures are reported to the menu instead of leaving it waiting
  indefinitely. Tile jobs are prioritized by distance to the requested center
  and capped to eight pending preparations per job type; map and terrain decoding
  overlap. Per-tile `.sco` and model configuration resolution/parsing is now
  scheduled on workers before scene publication; results are consumed and
  committed on the renderer thread, including attached-object parent assets.
  Scenery O3D/X mesh parsing and material-group vertex expansion are included
  in those worker results.
  Initial map load waits for configuration prep needed by the first active
  window. Road profile tessellation, road mesh generation, and texture path
  lookup plus water-sidecar parsing and surface geometry are now prepared on
  workers from tile/profile snapshots. Scenery texture path resolution is also
  captured in worker-prepared assets. Scenery material interpretation,
  bounding-radius calculation, and tree-preview geometry are prepared by asset
  workers; material batches reference existing mesh vertex storage rather than
  copying it. Later streamed road-buffer publication is limited to four
  batches per frame and the previous active window remains drawable until
  pending road batches drain. Menu startup also publishes incrementally; the
  non-menu startup path retains its synchronous initial-window wait.
  Scenery and terrain texture binding/creation, Diligent buffer creation/uploads,
  scene-tile publication, and batch registration remain synchronous on the
  renderer thread, so boundary stalls are still possible.
  Base ground-texture decoding now runs on the asset workers concurrently with
  map-wide indexing. Scenery- and road-referenced image decoding also runs
  during worker preparation. Active terrain jobs include ground-layer, detail,
  and mask image decoding in their prepared results; texture object creation
  and upload remain on the renderer thread.
  Road-geometry preparation is capped at eight tile-level worker jobs. Scenery
  configuration/model preparation is capped at eight unique asset jobs shared
  across tile requests, so assets referenced by multiple active tiles reuse the
  same in-flight result. Work already queued for a stale tile is allowed to
  finish, but results are discarded unless another requested tile still needs
  the result.
- [~] Keep shared-cache mutation, placement state, and Diligent GPU resource
  creation/upload/destruction on their owning threads; bound publication work
  per frame and keep the previous active window drawable while new tile results
  are incomplete. A reusable `core/ThreadAffinity.h` guard now backs the World
  collision-mutation checks and rejects off-owner access to public scenery-cache
  and map-tile-set methods, including reads, publication, and drawing. Guarded
  accessors are not `noexcept`, so misuse reports a `logic_error` rather than
  terminating through an implicit exception-specification violation.
  `OpenBusThreadAffinityProbe` checks owner-thread capture, off-owner rejection,
  and the supplied diagnostic; `OpenBusDiligentVulkanProbe` now verifies that
  off-owner scenery-cache publication and map-tile-set drawing throw the
  expected diagnostic before touching GPU state. The World collision-thread
  probe also passes.
  Rebuilt Berlin-Spandau MAN/HOF and
  Cotterell MAN scenarios both reached `ready` with `capture_ready=true` and no
  runtime error. Destruction of Diligent cache and tile-set GPU resources now
  logs and terminates on an off-owner-thread lifetime violation. A short
  installed-map benchmark completed and shut down cleanly; the fail-fast
  destructor path itself was not invoked. Tile-boundary frame-time, memory,
  and upload measurements remain open.
- [~] Measure tile-boundary p95/p99 frame time, memory, and upload cost;
  validate visual and collision continuity in-game. The preliminary traced
  benchmark found `updateDiligentMapTiles.publishAndRetireTiles` in 19 sampled
  Berlin-Spandau frames and 4 Cotterell frames. Their containing-frame p95/p99
  was 113/1,096 ms and 1,047/1,047 ms, respectively, but the samples include
  initial loading and do not isolate a controlled tile-boundary crossing; the
  very small counts make those tail values unsuitable as performance claims.
  Memory and upload bytes were not measured. A steady-state route crossing with
  before/after active-window and collision-continuity checks remains necessary.
- [~] AI traffic driving, pedestrian movement, signal advancement, and
  population searches run on a dedicated worker using value snapshots for
  actors, routes, humans, obstacles, and signal requests. The worker advances
  the shared traffic-signal controllers; the owner thread applies
  generation-matched motion/pose results and the worker does not mutate
  vehicles, scripts, renderer state, or ODE objects. Fixed-step accumulation,
  generation changes, blocker identity, population planning, signal clocks,
  and worker progress under population load have focused probes. The worker is
  active by default. A separate lifecycle probe verifies worker exceptions
  reach simulation and population callers consistently and that failed and
  idle workers shut down cleanly. Stress/replay determinism and lifecycle
  behavior under representative live traffic still need validation. A separate
  replay probe now advances a following/stopped-vehicle pair for 120 fixed
  worker ticks twice, asserts blocker resolution, and compares hashes of every
  returned motion, blocker, pose, heading, generation, and elapsed-time field;
  it also repeats a 64-actor, 120-tick synthetic traffic stress replay with the
  same full-result hash check. Representative live-traffic stress and replay
  validation remain open.
- [~] Collision mesh CPU preparation runs on workers; prepared static collision
  and terrain publish, and ODE geometry is removed, through the owning
  `MapCollisionStreamer::update` thread. `World` now rejects map-collision
  publication/removal from any thread other than its construction thread; a
  focused probe covers every mutation API and confirms rejected calls leave
  state unchanged. Existing collision now remains resident during fast travel
  until the destination geometry and collision are ready; the streaming probe
  covers unavailable geometry for both a previously loaded and a new destination.
  Worker failures now report attempt counts and make at most three total
  attempts with increasing delays; spawn readiness waits through retries and
  reports terminal failures. Retry budgets remain bounded for each tile while
  it stays in the desired collision window, despite unrelated geometry-window
  or vehicle-center changes; retry state is discarded when the tile leaves
  that window. `OpenBusMapCollisionStreamerProbe` covers a failing terrain tile
  across adjacent-window and radius changes, plus a fresh budget after a tile
  leaves and re-enters the window; it passes three repeated runs. Passive
  Cotterell and Berlin-Spandau MAN DL05 startups reached capture readiness
  without a runtime error, but did not traverse a seam. Stale
  collision cleanup is limited to one tile per update. Regressions cover that
  bound and repair a malformed terrain sidecar during the wait to verify
  recovery. Measured publication cost and live-map contact continuity still
  need validation before claiming hitch-free streaming. A focused synthetic
  seam probe loads adjacent flat
  terrain tiles through the streamer, verifies raycast height on both sides,
  walks the on-foot collision capsule across the boundary without losing
  contact, and drives a bus across it while checking chassis height and
  per-step height changes. This does not establish representative installed-map
  parity or player-visible streaming behavior.
- [~] Complete HOF-backed map state and validate remaining timetable/traffic
  control semantics. Scheduled player trips use the spawned bus's HOF and
  matched timetable routes, with selection and cancellation covered by focused
  lifecycle probes. Scheduled AI dispatch uses parsed departures only when a
  route matches an endpoint; unmatched map itineraries remain unsupported.
  A current-build compatibility probe using Berlin-Spandau, the selected
  MAN_DL05 `Spandau 94.hof`, and the active date 1994-06-15 reported 129
  scheduled/passenger routes, 36 HOF-matched routes, and 1,037 selectable trips
  across four lines and six courses. It also selected a catalog trip through
  `PlayerTimetableController` without constructing AI road routes. The same
  map/HOF pair without the active date produced zero matches, so date selection
  is required when validating this map; eligibility comes from timetable stops
  and courses, not AI route availability. A synthetic regression now carries
  that guarantee through catalog selection with no actor route and a missing
  stop pose; `OpenBusMapTrafficRuntimeProbe` passes.
  A separate live run on 2026-12-14 selected actual entry `130 / course 1 /
  trip 217` from `/api/v1/state` for Berlin-Spandau, MAN_DL05, and
  `Spandau 94.hof`; the game-thread command succeeded and the player-timetable
  UI showed the active trip. The existing “Cancel trip now” action removed the
  panel without a runtime error. AI traffic diagnostics were recorded
  separately, and no driving input was sent. Natural trip completion was not
  tested; the cancellation path satisfies the lifecycle check. Evidence:
  `captures/OB-C1-PLAYER-TRIP-LIVE-20261214T224620Z-505b9d29/`.
  Linked SCO signals use fixed phases and native-format conditional stop/jump
  controls, with cycle initialization from selected map time. Native stop-line
  placement, `signalroutes.cfg` routing, remaining timetable matches, and full
  OMSI parity remain unverified; the inspected Grande Porto signal-route file
  is only a header/template.

### GPU visibility and draw submission

The experimental OpenGL indirect-draw and query-occlusion paths were removed
with the legacy renderer. The production Diligent Vulkan renderer uses CPU-side
visibility and Diligent draw submission; no OpenGL compute-culling backend or
query mode remains.

- [~] Profile Diligent visibility and draw submission on representative maps
  before considering GPU-driven culling or batching. A sampled Windows Release
  trace now covers Berlin-Spandau and Cotterell with MAN DL05 at 1280x720:
  60 warmup frames, 120 frames per phase, one repeat, every fourth frame
  sampled, and a 500-us scope threshold. Each trace contains 165 `frame.main`
  samples. Frame p50/p95/p99 was 14.21/50.03/74.09 ms on Berlin-Spandau and
  8.56/34.45/60.71 ms on Cotterell. `DiligentFrameRenderer::renderFrame`
  p50/p95/p99 was 8.10/17.12/22.14 ms and 5.63/15.44/24.98 ms, respectively.
  Reflection scopes had 72 and 44 samples; their p95 was 15.16 ms and 22.16 ms.
  These are traced, sparsely sampled measurements, not uninstrumented frame
  baselines; the low sample count and reflection outliers prevent conclusions
  about optimization priorities. Preserve conservative fallback behavior.
  Raster output, ordering, main/reflection view parity, and repeatable
  uninstrumented performance comparisons remain open before GPU-driven culling
  or batching is considered.
- [~] CPU trace JSON records its main-thread frame stride, minimum scope
  duration, and event cap so sampled captures remain self-describing; the
  render-benchmark parser ignores this extra metadata while reading trace events.
  Case-insensitive `.sco` aliases share one scenery-asset cache key on Windows
  without changing metadata-cache identity. Representative in-game scenes and
  mirror views still need visual and performance validation.

### Broader performance and platform validation

- [~] Dense night-scene map lighting already has a user-selectable
  `lighting.scenery_light_limit`; the documented `OPENBUS_MAP_LIGHT_LIMIT`
  override now applies at runtime, with `0` disabling map lights while INI
  value `0` remains unlimited. A preliminary BRT Berlin midnight benchmark on
  an AMD Phoenix1 integrated GPU, 1280x720, VSync off, and 50% render scale
  measured baseline-phase GPU p50 at 49.1 ms unlimited, 36.6-37.0 ms with a
  128-light cap, and 21.9-22.0 ms with a 64-light cap (60 samples per run,
  one unlimited and two runs at each cap). CPU-frame p50 was 48.6 ms,
  32.3-34.4 ms, and 19.0-19.3 ms, respectively. A runtime override run with
  `OPENBUS_MAP_LIGHT_LIMIT=64` while the INI remained at 128 measured 21.2 ms
  GPU p50. However, 64-light GPU p95 remained 57.9-59.1 ms and frame p95
  78-81 ms; this improves typical throughput but does not establish a
  tail-latency fix. Keep unlimited defaults and existing presets unchanged
  until broader visual and performance validation is complete. For immediate
  tuning, try the existing 64-light UI option and compare in the affected map.
- [ ] Repeat paired, randomized night-scene runs at 64, 128, 512, and unlimited
  across representative dense and ordinary maps and at 720p/1080p. Record
  asynchronous GPU time and CPU frame p50/p95/p99, use equal warmup and
  steady-state sample counts, compare VSync on/off, and retain image captures
  to quantify which lights disappear. Do not compare traced timings directly
  with uninstrumented frame baselines.
- [ ] Instrument GPU work by pass (main opaque scenery, transparent scenery,
  reflections, and composition) using nonblocking duration queries; separately
  retain CPU preparation/submission and `present` wait measurements. The
  supplied profile's roughly 124 ms average `endFrame.present` versus 10 ms
  main composition does not by itself distinguish swapchain pacing from GPU
  queue backpressure. Confirm the largest cost before changing render paths.
- [ ] Investigate high p95/p99 frame spikes independently from median lighting
  cost. Correlate GPU queries with map/scenery texture uploads, streaming,
  simulation/scripts, reflections, and swapchain waits; compare cold-load and
  settled scenes. The 64-light benchmark reduced median time but retained
  large tail spikes.
- [ ] If the fixed cap is still too costly, prototype tiled/clustered forward
  light lists before replacing the renderer. The current pixel shader evaluates
  selected point lights per fragment, while selection is nearest-per-view;
  test conservative screen-tile/range culling and brightness/projected-impact
  prioritization for opaque, transparent, main, and reflection views. Preserve
  stable light selection to avoid flicker, and compare GPU time, memory, and
  visual output against the fixed-cap fallback.
- [ ] Evaluate a deferred-lighting prototype only if tiled forward lighting
  fails the target. The current scene targets are color, motion/validity, depth,
  and optional linear depth, not a material G-buffer. Measure the additional
  G-buffer bandwidth and memory cost on integrated/UMA GPUs, plus MSAA and
  transparent-material handling, before considering a production deferred
  path.
- [~] Temporal upscaling: FSR 2.2.1 and DLSS Super Resolution providers are
  integrated in the Diligent Vulkan renderer, with automatic cross-provider
  fallback, jittered projection, and menu/preference controls. FSR 2 is
  validated on AMD Phoenix1 (RADV). On the BRT Berlin benchmark at 1280x720,
  FSR Quality (853x480 internal) reported a frame p50 of 13.1 ms against
  12.8 ms for the non-upscaled path at 92% scale. The FSR dispatch costs
  about 0.8 ms on this iGPU, and the scene is largely CPU/present-bound at
  this resolution. Higher output resolutions are expected to benefit more.
  Remaining work:
  - [ ] Verify DLSS on an NVIDIA RTX GPU on both Linux and Windows,
    including the jitter sign, motion-vector scale, and the driver-update
    reason path.
  - [ ] Add DLSS Frame Generation / FSR 3 frame interpolation. This needs
    swap-chain/present integration, HUD-less color, a UI composition path,
    and latency (Reflex/anti-lag) handling. Expose it only on verified
    combinations.
  - [ ] Generate reactive and transparency/composition masks for
    transparent, alpha-tested, and particle passes to reduce ghosting on
    glass, foliage, and rain.
  - [ ] Write sky and far-plane motion vectors from camera rotation so the
    upscaler can reproject distant pixels.
  - [ ] Supply real exposure/pre-exposure once the renderer has an
    auto-exposure stage, and evaluate per-provider sharpening defaults.
  - [ ] Profile the FSR dispatch cost on integrated GPUs with per-pass GPU
    timestamps, and evaluate an RCAS-only or spatial (FSR 1) fallback for very
    low-end devices.
  - [ ] Consider XeSS as a third provider.
- [ ] Consider an opt-in adaptive scenery-light budget only after reliable
  per-pass GPU timing exists. Use a user-selected quality ceiling, measured
  frame-time target, and hysteresis for cap changes; preserve fixed limits and
  unlimited lighting as deterministic choices and keep adaptive behavior off
  by default until visual stability and recovery are validated.
- [ ] Integrate and validate an optional persistent compiled-vehicle cache and
  transform-palette batching. Preserve source files, dynamic part behavior,
  transparent ordering and special passes; fingerprint complete dependencies,
  bound memory and fall back safely to source loading. Verify real vehicles,
  mirrors and multiple maps before enabling the path by default.
- [~] The experimental vehicle O3D snapshot coordinator now shares its
  in-flight count and logical source-byte reservations across coordinators;
  focused probes cover simultaneous admission, duplicates, completion and
  abandonment. This does not bound parser/codec allocations, direct cache
  calls or directory work. Production integration still requires complete
  aggregate limits, build identity and dependency closure.
- [~] Reflection, async loading, texture scaling, and material batching are
  opt-in/performance-sensitive paths and need repeatable comparison runs.
- [~] Compare the vehicle draw-list/material-selection reuse and static
  ground/grid VBO changes using repeated, uninstrumented runs; report frame
  p50/p95 and keep traced scope totals separate from frame time. A
  benchmark smoke run on Cotterell now reports per-phase p50/p95/p99 wall-clock
  frame times, including `endFrame` presentation, and emitted all five phase
  summaries with the expected sample counts. `OpenBusRenderBenchmarkStatsProbe`
  covers empty, single-frame, odd/even sample sets, and nearest-rank upper
  percentiles. This verifies reporting only; it does not replace repeatable
  before/after runs or memory/upload measurements.
  current-worktree Release baseline was collected at 1280x720 with tracing
  disabled, 60 warmup frames, and 3 repeats of 120 frames per phase (360
  samples per phase). Berlin-Spandau p50/p95 ms: baseline 22.44/29.78, camera
  18.85/33.88, zoom 22.87/26.24, driving 22.49/24.68, dashboard 12.73/16.15.
  Cotterell p50/p95 ms: baseline 15.09/16.67, camera 9.20/19.53, zoom
  16.84/22.99, driving 15.70/16.89, dashboard 8.62/9.78. The working tree was
  already dirty and no matching pre-change binary was available, so these
  numbers cannot attribute gains or regressions to the draw-list/material or
  VBO changes. Repeatable before/after runs and memory/upload measurements
  remain open.
- [~] Traffic driving reuses overlapping curvature samples and filters following
  and priority candidates with spatial indexes, retaining same-route leaders and
  conservative fallbacks. `OpenBusMapTrafficRuntimeProbe --benchmark-traffic-scale`
  covers 333 separated actors, while `--benchmark-junctions` hashes junction
  state on every update. Uninstrumented Linux release runs measured
  approximately 22.3-23.6 ms/update before and 20.0-20.8 ms/update after for
  the synthetic 333-actor case; junction results were approximately 4.1-4.6
  ms/update with matching state hashes. Re-profile representative in-game
  traffic and validate dense junctions and variable simulation timesteps.
- [~] Following searches use a tighter conservative radial candidate range and
  reuse heading calculations; arbitration reuses per-actor hold state and
  lookahead reuses each segment's vehicle speed limit. The runtime probe checks
  speed-limit changes at segment and loop boundaries and offers
  `--benchmark-traffic-dense` for 333 nearby parallel actors. Paired,
  uninstrumented Linux release runs showed overlapping timing ranges, so the
  performance impact on representative maps remains unconfirmed. Profiling
  now separates following candidate collection from evaluation, and initial
  footprint construction from active junction claims. Worker-rate adaptation
  now smooths requested-rate changes and only updates the worker when the
  configured rate has changed materially, avoiding per-render-frame lock and
  wakeup churn. Validate rate stability under real backlog and high-load
  captures; do not change timestep or backlog behavior without those measurements.
- [~] Traffic actors more than 500 m from the main camera use 2 m curve-speed
  sampling, promoted back to full sampling inside 400 m. Following, collision,
  signal, junction, obstacle-clearance, and authored speed-limit checks remain
  full detail; coarse curve samples use an extra braking margin. The 333-actor
  synthetic lookahead benchmark had matching distance/speed sums and median
  update time of 19.30 ms reduced-detail versus 21.35 ms full-detail across
  three paired runs. These are preliminary straight-route Linux measurements;
  validate curved routes and representative in-game traffic before claiming a
  general speedup.
- [~] Large groups sharing an open directed route now build a per-substep
  route-distance index and inspect only plausible leaders in the braking and
  response horizon, while retaining the spatial candidates and full checks.
  Small groups and closed/loop routes retain the previous exhaustive route scan
  to preserve seam behavior. The 1,000-actor shared-route benchmark completed
  at 24.75 ms/update in one Linux release run; compare repeated baseline and
  optimized captures before claiming a speedup, and profile loop-heavy traffic.
- [~] Same-route traffic skips redundant priority pairs and crossing reservation
  candidates, and reuses exact junction-preview footprints where available.
  `--benchmark-queue` exercises 104 queued vehicles and hashes their state;
  `OpenBusMapTrafficDenseQueueProbe` verifies clearance and braking. Use
  `OPENBUS_TRACE_TRAFFIC_DETAIL=1` for opt-in lookahead speed/clearance scopes.
  An uninstrumented RelWithDebInfo run measured 1.05 ms/update before versus
  0.81-0.83 ms/update in three later runs, with matching queue state hashes;
  timings are preliminary and unpaired. Measure crowded in-game routes and
  junctions; shared geometry and lane indexing across different routes remain
  possible future work.
- [~] Collision broad phases reuse per-substep vehicle/obstacle diagonals,
  and junction occupancy is cached until the actor moves. The dense and mixed
  dimension/rear-axle queue probes check braking and clearance. Uninstrumented
  RelWithDebInfo samples measured 0.84 ms/update before versus 0.70-0.76 ms
  afterward on the 104-vehicle queue, with matching state hashes; these runs
  are unpaired. Compare representative in-game frame times before estimating
  the benefit.
- [~] Transmap-transparent batches keep their original vertex buffer and draw
  triangles through a cached, view-sorted index buffer, avoiding full vertex
  reordering and upload for each view. Index buffers are bounded to three view
  directions per batch; profiler scopes separate cache hits, CPU sorting, and
  index uploads. Measure the new scopes in a crowded scene to quantify
  frame-time improvement.
- [~] Within each traffic substep, junction ranges and unchanged actor
  footprints are reused, and claim-section overlap checks are shared across samples.
  The traffic probe checks stationary leaders resuming across an occupancy-cell
  boundary. In three uninstrumented Linux release comparisons, the junction
  benchmark kept the same state hash and took 4.39-4.61 ms/update versus
  4.51-4.77 ms/update before; timings still need representative map validation.
- [~] `RenderLoopDraw.cpp` now filters scenery traffic segments to the active
  tile window once per debug draw and reuses that ordered view for endpoint
  lookup, path geometry, signal stop lines, and signal details. Traffic routes
  are filtered by their indexed owning tile before route construction; their
  active first segments are reused for endpoint lookup and debug geometry.
  A traffic-runtime probe compares the pre-filtered results with the previous
  route-first selection, including ambiguous IDs and multiple tiles. The
  behavior overlay reuses its per-frame current actor poses and shares each
  predicted pose between its trajectory and reservation boxes. Other diagnostic
  pose samples remain; measured overlay performance and visual parity remain
  to be validated on representative maps.
- [~] `Vehicle::drawBatch.prepareAndSubmit` now separates CPU material
  preparation from draw submission for trace attribution. Measure both in a
  representative crowded scene; test same-view transmap depth-prepass reuse
  only if material assembly remains material after the existing state caches.
- [~] Reflection trace scopes separate setup, per-target visibility, resize,
  clear, draw, and restore. The viewport is passed from the app-owned
  `RenderLoop::viewport_`; the reflection path does not query `GL_VIEWPORT`.
  A longer capture is still needed to establish setup cost and verify
  framebuffer/context transitions before considering further caching.
- [~] A supplied 429-frame profile attributes 358.8 ms across 243 reflection
  target draws (1.476 ms/draw, about 0.84 ms per main frame) and 274.8 ms across
  428 `vehiclePlacementAndStuckCheck` calls (0.642 ms/call). Reflection refresh
  can be capped independently with `OPENBUS_REFLECTION_MAX_FPS` or reduced with
  `OPENBUS_REFLECTION_INTERVAL`; the AI worker can be capped independently of
  rendering with `OPENBUS_MAX_FPS` or fixed with `OPENBUS_AI_HZ`. The placement
  scope also performs per-frame render-pose interpolation and passenger/route
  transitions, so split and measure the stuck/deadlock scan before reducing its
  cadence. Keep fixed-step ODE and general vehicle/map script updates on their
  existing schedules unless a separate correctness-preserving design is tested.
- [~] The repeatable render benchmark measures frame time and now records
  reflection size/interval, texture scale, material batching, and CPU trace
  scopes. The loading benchmark covers startup. Representative comparison runs
  remain outstanding.
- [~] A fresh Windows Clang Release build with tracing configured and linked
  `OpenBus` in a temporary build directory. The Linux profile helper passes
  Bash syntax and `--help` checks under Git Bash, and the Windows render
  benchmark wrapper's `--help` smoke check passes. Native Linux clean-build and
  in-game helper smoke validation remain outstanding.
- [~] Focused clang-format checks pass for changed ranges, and clang-tidy runs
  using the exported Windows compile database. The repository-wide checks still
  report existing formatting/lint warnings outside the touched ranges. Linux
  application builds and focused probes have since been run.

Done when performance options have documented tradeoffs and both primary build
platforms have a reproducible build-and-smoke procedure.

## 7. Final release gate

- [~] The Windows `test.bat` run now passes 169 of 170 registered CTests;
  `OpenBusLoggerProbe.write-failure` skips because `/dev/full` is unavailable.
  The first full run exposed a stale Diligent daylight assertion and, after
  correcting it, a fixture that returned temporary scenery placements despite
  the bridge retaining borrowed paths. The assertion now matches the tested
  production policy, the fixture retains its placements, and the bridge
  requires an lvalue source with reference-returning placements. The renderer
  and scene-lighting probes also passed three repeated runs each. This is not
  a clean Linux build or a substitute for the remaining runtime and
  native-parity gates.
- [~] Run the complete screenshot matrix for MAN DL05 and E400, retaining the
  build revision, asset revision, logs, and expected results. MAN DL05 has
  native HTTP captures for clear, fog, rain, and snow at noon and 23:00 on BRT
  Berlin; a post-fix E400 capture on BotW 2.9 also completed with all standard
  views. A later paired Berlin-Spandau matrix captured MAN DL05 and Studio
  Polygon 400MMC at the same default spawn, on 2026-12-14, for clear, fog,
  rain, and snow at 12:00 and 22:00. Each weather transition advanced at
  least 31 simulation seconds before capture. The same executable produced
  48 decodable 1920x1080 images per bus, with no error-level log entries but
  3,279 MAN and 3,271 E400 warnings, including an unavailable E400 destination
  texture and unsupported map directives. No HOF was selected for either bus,
  so this is not timetable evidence. Views are not a controlled pixel
  comparison. OMSI app build
  26942573 is recorded, but a full transitive asset revision and expected
  native-image baseline remain unavailable. Reflection-specific capture,
  native visual parity, and a complete screenshot gate remain open. A tested
  operator-assisted harness now launches OMSI minimized, requires a fresh
  window-mode log entry, bounds the owned window before showing it, and
  restores captured settings after exit; see
  [OMSI_COMPARISON_HARNESS.md](Docs/OMSI_COMPARISON_HARNESS.md). The preflight
  verified a 1280x800 window and exact restoration, but Windows foreground
  ownership prevented menu interaction, so no native map capture or paired
  comparison was produced. A separate experimental MCP stdio sidecar exposes
  selected OMSI SDK operations and raw memory access; a read-only OMSI startup
  test and a disposable-process memory read/write probe passed. The launcher
  also verified a requested 960x640 Windows client area, but this is not
  evidence of the game's D3D viewport or the reported centering issue being
  fixed. A modified native RPC plugin verifies pipe ownership and pairing;
  synthetic calls pass, and an opt-in window-thread dispatcher enabled native
  allocation, memory write/read, and freeing at the OMSI startup menu. The
  generic function invoker also returned the correct PID from a harmless
  Windows function inside OMSI. A foreground menu helper loaded a disposable
  Grundorf copy and measured a 960x640 D3D9 backbuffer and viewport at (0,0),
  but another run reported an OMSI floating-point error. A later manual vehicle
  placement left the fixture unresponsive with player vehicle index -1; a
  time-dialog experiment also failed SDK and log readback. Loaded-map rendering,
  bus/time/camera automation and paired captures
  remain open. See [OMSI_MCP_VALIDATION.md](Docs/OMSI_MCP_VALIDATION.md). Evidence:
  `captures/OB-RC-MAN-WEATHER-20261217-paired/` and
  `captures/OB-RC-E400-WEATHER-20261217-ready-retry/`. Additional
  native HTTP captures now cover Baumgarten with MAN DL05 and Gemini G1,
  Berlin-Spandau with a Gemini Roadcar, Bowdenham V5, Borzsony-Fictional,
  Bristol Airport, Cranleigh, DBC_Map, Express 91.06, Project_Numazu, London,
  and Yorkshire with their selected Gemini variants.
  DBC_Map reached ready and produced the standard views, but its log contained
  488 warnings, including 46 itinerary-inaccurate route-prefix fallbacks, and
  no HOF was selected. These are startup/render captures, not warning-free
  validation or the required same-map/weather matrix. Express 91.06 now also
  reached ready and produced the standard views with a Gemini HX08, but its
  log contained 393 warnings and no HOF was selected. These additional map
  captures do not replace the required same-map/weather matrix or establish
  timetable eligibility. Yorkshire also reached ready and produced the
  standard views, but logged 293 warnings and two error-level scenery-config
  skip diagnostics (13 skipped config diagnostics total), plus seven partial
  route-prefix fallbacks; its `[shadow]` placement remains unresolved.
  The local shared-object-model decomp notes confirm a `[shadow]` parser branch
  but leave its payload, state scope, ordering, and interaction with `[isshadow]`
  unknown; no Ghidra instance is currently available to investigate further.
  Keep the existing diagnostic for pre-mesh `[shadow]` rather than inferring
  that it applies to the next mesh or the whole object.
  Project_Numazu reached ready and captured the standard views, but logged 80
  warnings and no complete AI route (10 partial prefix fallbacks); no HOF was
  selected. All of these remain startup/rendering checks, not timetable
  validation. London reached ready and captured the standard views, but logged
  273 warnings, including 26 partial AI route-prefix fallbacks (one complete
  route), and no HOF was selected. Vienna_2005_Line_24A's scenario job failed
  because the installed map directory contains no terrain/tile payloads and
  provides no valid spawn entry points; it remains blocked, not validated.
- [~] Remove or label stale claims in README and the reference documents.
  The high-FPS profiling guidance in README has been checked against the CPU
  trace, GPU timer, and reflection setting consumers. Context-version wording
  was checked against window creation and corrected in README, the OpenGL API
  audit, the compute-culling guide, and the BGFX probe's GLSL compatibility
  note. Windows scenery-alias cache behavior is also documented in the
  scenery-status page. The map-status page's stale claim that `[AIPassFactor]`
  was unapplied now matches the runtime and compatibility matrix; README also
  states the current scaling and remaining native group/state gaps. README's
  map-loading prose distinguishes asynchronous setup-menu preparation from the
  synchronous direct-spawn initial-window and collision wait; the feature
  summary table and streaming section now use the same distinction. The README
  now describes active date-selected Chrono tile overlays and supported
  `[selobject]`/`[selspline]` edits, while retaining the date-advance and
  cross-tile/native-precedence limits. The compatibility matrix now separates
  worker-based map-wide indexing, setup-menu preparation, and the direct-spawn
  wait. The map implementation status no longer carries an obsolete
  Cotterell-route diagnostic; it records the recovered 110/204 U18/X18 prefix,
  the confirmed spline 14280-to-14292 graph break, and the limited line-12
  dispatch validation. The BUS status page, native bus-model reference, and
  consolidated keyword index now describe the approximate script-selected
  `[spotlight]` renderer instead of claiming that it only warns or has no
  runtime behavior. The timetable reference now distinguishes OpenBus
  player/HOF eligibility from AI route construction and records the Berlin
  selection evidence without implying OMSI parity. The broader README and
  reference-document review remains open.
- [x] Review generated JSON, texture logs, crash output, and profiling output
  for accidental repository artifacts. Removed the stale tracked crash report
  and dump, which included a machine-local path, and ignored future crash
  outputs. Profiling captures remain in the ignored `render-benchmark-results`
  directory; no generated trace, benchmark, or texture-log files are tracked.
- [ ] Mark this file complete only after every remaining item is either done or
  explicitly moved into an approved out-of-scope list.
