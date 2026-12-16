# OpenBus Release Cycles and Swarm Plan

## Purpose and source of truth

This plan turns the implementation checklist in [TODO.md](../TODO.md) into
dependency-ordered release cycles that can be staffed by parallel work swarms.
TODO.md remains the authoritative feature checklist; this document owns cycle
order, parallel boundaries, and release gates. Update both when scope or a
blocker changes.

The plan is an execution proposal, not a release certification. The current
backlog is broad and many `[~]` entries mean implementation exists but runtime,
edge-case, or native-parity evidence is still incomplete. Do not convert an
evidence gap into a completed feature by changing wording alone.

### Planning snapshot

As of 2026-12-14, TODO.md contains 186 checklist entries: 7 `[x]`, 176 `[~]`,
and 3 `[ ]`. The final `[ ]` is the overall completion gate. There are no
explicit priority labels in the checklist, so the priorities and cycle order
below are assigned by release risk and dependency, not by an existing product
commitment.

The current release-readiness report records representative successful
scenarios but not full corpus validation or OMSI parity. It reports installed
corpora of 48 maps, 761 vehicle configurations, and 79,988 scenery objects.
Map dependency scans remain incomplete, and documented asset, runtime, and
platform gaps remain. See
[RELEASE_READINESS_UNVERIFIED.md](./RELEASE_READINESS_UNVERIFIED.md) for the
evidence and current limitations.

## Priority policy

Use these priorities when splitting checklist entries into executable cards:

| Priority | Meaning | Scheduling rule |
|---|---|---|
| **P0 — release safety** | Crashes, data corruption, unbounded waits, unsafe physics, thread-ownership violations, or failures that prevent starting/capturing a supported scenario. | First available implementation and validation capacity. Block a release candidate if unresolved. |
| **P1 — core supported runtime** | Correct player controls, vehicle/map startup, collision and streaming, timetable eligibility, or a documented supported path that fails in a representative scenario. | Complete before broad compatibility work; include focused regressions and a runtime smoke. |
| **P2 — compatibility breadth** | Config/parser coverage, map and vehicle corpus validation, traffic lifecycle, and documented feature completeness. | Run in parallel by ownership area after P0 interfaces are stable. |
| **P3 — fidelity and optional capability** | Visual/native parity, broader performance work, or optional bake functionality that is not needed for authoritative source loading. | Do not displace P0/P1. Keep parity claims qualified until reference evidence exists. |

An item can have implementation priority and still be **blocked**. Blocking
conditions such as missing reference assets, inaccessible OMSI runtime,
unresolved native semantics, or incomplete dependency closure must be recorded
on the work card; they are not permission to infer behavior.

## Cycle sequence

Timeboxes are planning defaults, not delivery promises. Use a two-week cycle for
feature work and a one-week stabilization/release-candidate cycle. Re-estimate
after Cycle 0 once swarm capacity and runtime access are known.

### Cycle 0 — Backlog packaging and release gates

**Goal:** make the existing checklist schedulable without starting overlapping
implementation work.

**Work**

- Split each remaining `[~]` and `[ ]` entry into bounded cards with an
  observable acceptance condition, focused probe, runtime evidence (if needed),
  owning module/files, dependencies, and a named blocker or `none`.
- Separate implementation cards from evidence-only cards. Preserve `[~]` until
  both required implementation and evidence are complete.
- Attach current build/test commands and representative map/vehicle/HOF
  scenario inputs to the cards that need them.
- Identify shared-file hotspots and assign one integration owner per hotspot
  before parallel code work starts.

**Swarm lanes:** one triage lane per TODO section; no two lanes rewrite the same
checklist entry or edit the same source files. A release coordinator resolves
duplicate work and dependency order.

**Exit gate:** every active checklist item has a priority, owner area,
acceptance condition, dependencies, and status (`ready`, `in progress`,
`evidence blocked`, or `implementation blocked`). The two currently unchecked
features remain blocked until their documented prerequisites are met.

#### Initial swarm-selected card batch

The first read-only triage swarm identified these bounded local cards. This is
the initial execution batch, not a claim that all 186 checklist items have been
decomposed:

| Card | Priority | Scope and acceptance | Status |
|---|---|---|---|
| **OB-WEATHER-CABIN** | P1 | Verify independent per-vehicle fallback temperature, scriptless convergence toward ambient, authored-script precedence, and finite deterministic zero-timegap updates. Add only missing focused regression coverage or fix a directly related defect. | Verified locally: `OpenBusScriptInputRuntimeProbe` passes two-vehicle isolation, ambient convergence, authored-script precedence, and 64 finite, unchanged zero-timegap updates. No runtime defect found; native thermal-rate parity remains open. |
| **OB-TEXT-ENCODING** | P2 | Verify deterministic Windows-1252 and malformed-byte behavior in text displays, while preserving alignment 0–5, grid spacing, and authored texture behavior. Add only missing local tests or a narrowly required fix. | Verified locally in `src/scripting/ScriptTextures.cpp` with synthetic-font assertions in `OpenBusMapPlacementLabelProbe`: UTF-8/Windows-1252 equivalence and deterministic malformed-byte output pass through the shared script text-texture path used by vehicles. This is not a full vehicle render; native font/image parity remains open. |
| **OB-C0-AI-01** | P1 | Verify presence-only `[useLowAIList]`, `[AIPriorityScheduled]` bounds/defaults, filename precedence, and priority eligibility without changing undersized-pool policy. | Verified locally: `OpenBusMapAiSettingsProbe` builds and passes. Native Chrono/source-file interaction and exact allocation parity remain open. |
| **OB-MAP-ASSET-AUDIT** | P2 | Run the existing dependency checker on one representative map and a valid Chrono transition; record inputs, findings, completeness, and exit status. Do not call the map bake-ready while dependencies remain unresolved. | Execution complete: Bad Karlstein, OMSI Steam app build 26942573, 69 tiles, four independent Chrono variants, one date-selected timetable state, 1,376 findings, exit 1 / incomplete. The audit card is done; dependency closure and bake readiness remain blocked. |
| **OB-C0-MAP-01** | P2 | Compare one representative map's surface-placement diagnostics with `OPENBUS_MAP_SURFACE_HEIGHT_FALLBACK` disabled and enabled; preserve floating/buried/aligned categories. | Executed on Bad Karlstein (OMSI 2.2.032): 69 tiles, 213 placements. Fallback changed aligned 14→15 and terrain-relief-crossing 19→18; floating 7, buried 0, spline-aligned 172, and incomplete terrain-hole 1 stayed unchanged. Both runs exited 1 due to warnings/incomplete checks; no native parity claim. |
| **OB-C0-TC-01** | P1 | Run focused traffic-control probes for selected-time initialization, stop/jump conditions, player `[approachdist]`, and rule/group priorities. | Focused traffic runtime, model/SCO config, and 10 junction/following probes passed. The parsed player `[approachdist]` runtime-consumption gap was closed locally by **OB-C1-APPROACHDIST-RUNTIME**. Turning-approach, stop-line, and native right-of-way parity remain open. |
| **OB-C1-APPROACHDIST-RUNTIME** | P1 | Add a focused end-to-end regression proving a parsed player `[approachdist]` reaches runtime signal-request/stop behavior, including threshold boundaries and default behavior. | Verified locally: `OpenBusPlayerSignalApproachProbe` parses SCO fixtures, exercises production request logic, and passes configured 12.5 m/default 50 m boundary, inside, and outside cases. `OpenBus` and the probe build; 1/1 test passes. Native stop-line semantics and parity remain open. |
| **OB-WEATHER-WETNESS** | P1 | Verify bounded/finite front, normal, and wiped wetness; continuous, intermittent, and washer clearing; zero-timegap stability; and authored-script precedence. Keep rain/shelter/wind/visual parity limits explicit. | Verified locally: non-finite starting wetness is sanitized before clamping; the focused probe passes bounds, wiper modes, washer clearing, zero-timegap stability, and authored precedence on native OSC and Lua. Rain/snow, sheltered/indoor, wind, vehicle-motion, and washer-visual semantics remain open. |

**OB-MAP-ASSET-AUDIT evidence record:** the audit ran against OMSI Steam app
build `26942573` (`appmanifest_252530.acf`); no map-specific revision was
available. It scanned 69 Bad Karlstein tiles, four independent Chrono tile
variants, and one date-selected timetable state for `Wanderbus_1979`
(`1979-04-01` through `1979-10-31`). It found 1,376 issues: 1,163 unsupported
sections, 136 unsupported tile sidecars, 30 unclassified map files, nine
unsupported map companions, four unclassified Chrono files, and 34 other
findings. The checker returned exit code 1 and `complete=false`.

```powershell
& "C:\Users\blane\Desktop\OpenBusTest\build-ninja\OpenBusMapAssetCheck.exe" `
  "C:\Program Files (x86)\Steam\steamapps\common\OMSI 2\maps\Bad Karlstein" `
  "C:\Program Files (x86)\Steam\steamapps\common\OMSI 2"
```

**OB-C0-MAP-01 commands:** run once with each fallback value; the checker
reported 1,390 positioning-input issues and one incomplete/indeterminate
terrain-hole case in both runs. The only classification delta was one
terrain-relief crossing becoming aligned.

```powershell
$env:OPENBUS_MAP_SURFACE_HEIGHT_FALLBACK='0'
.\build-ninja\OpenBusMapModelPositionCheck.exe `
  'C:\Program Files (x86)\Steam\steamapps\common\OMSI 2' `
  --map 'C:\Program Files (x86)\Steam\steamapps\common\OMSI 2\maps\Bad Karlstein'
$env:OPENBUS_MAP_SURFACE_HEIGHT_FALLBACK='1'
.\build-ninja\OpenBusMapModelPositionCheck.exe `
  'C:\Program Files (x86)\Steam\steamapps\common\OMSI 2' `
  --map 'C:\Program Files (x86)\Steam\steamapps\common\OMSI 2\maps\Bad Karlstein'
```

**OB-C0-TC-01 commands and gaps:**

```powershell
ctest --test-dir build-ninja --output-on-failure -R `
  '^(OpenBusMapTrafficRuntimeProbe|OpenBusModelConfigProbe|OpenBusSceneryObjectConfigProbe)$'
ctest --test-dir build-ninja --output-on-failure -R `
  'OpenBusMapTraffic(IncrementalLaneNetwork|TJunction|JunctionSubstep|RightOfWay|PriorityOrder|DenseQueue|MixedQueue|OppositeLane|CloseFollower|LowSpeedStop)Probe'
```

The three core tests and ten focused traffic tests passed. Model/SCO probes
verify `[approachdist]` parsing, and the traffic runtime probe uses a zero
approach distance in one request case; neither proves player runtime
consumption of a parsed value. Add that focused test before closing this card.

These are deliberately narrower than the broader weather, display, and
dependency-closure epics. Native cabin rates, OMSI font/image parity, unresolved
asset semantics, and complete bake readiness remain separate evidence gates.

#### Cycle 0 follow-up triage batch

A second read-only triage swarm split the remaining checklist by ownership area.
The cards below package representative high-priority evidence work; they do not
close Cycle 0 or represent a complete decomposition of the TODO. Keep each
runtime-only card separate from implementation completion.

| Card | Priority / cycle | Outcome and owner area | Dependencies and verification | Status |
|---|---|---|---|---|
| **OB-C1-WHEEL-LIVE-POSE** | P1 / Cycle 1 | Capture MAN DL05 and E400 in stationary, steering, bump-traversal, and motion states in both rendering modes. Compare wheel mounts, rotation, and suspension; track tire/arch appearance separately as visual-fidelity evidence. Owner: vehicle wheel animation and capture probes. | Requires both installed vehicle assets, controllable driving inputs, and default/ODE capture modes. Run `OpenBusCameraMathProbe` and `OpenBusPhysicsStressProbe`; retain dynamic captures because probes do not prove model-specific poses. | Partial: `OpenBusCameraMathProbe`, `OpenBusPhysicsStressProbe`, `OpenBusPhysicsProbe`, and `OpenBusGameControlApiProbe` pass. A pre-fix diagnostic found `physics_frozen=true` despite render-loop `paused=false` for an in-bus startup. The initial front/rear freeze policy now follows `!benchmarkMode && !startupSelection.spawnInBus`. Post-fix steering-only replay verified `physics_frozen=false` and steering-target/front-wheel angle response in all four MAN DL05/E400 × default/ODE cases. Targets reached approximately ±0.3013 rad for MAN DL05 and ±0.4293 rad for E400; front wheel angles followed and returned to center. Only zero-throttle/brake steering was sent. The observed peak speeds (0.0085–0.0139 m/s) were passive settling, not a deliberate motion test. A later passive Berlin-Spandau/MAN DL05 startup reached `capture_ready=true` and reported `physics_frozen=false`, `paused=false`, no runtime error, and zero steering target; it sent no controls. A read-only review of the available map/runtime evidence could not establish a safe reproducible route or named bump target. Motion and bump checks remain blocked pending an evidence-backed route and target, with a permitted speed boundary. Stationary and steering behavior are evidenced, but motion, bump traversal, and tire/arch clearance remain open, so this is not a pass. Evidence: `captures/OB-C1-WHEEL-LIVE-POSE-20261214T234731Z-angle-replay/`, `captures/OB-C1-WHEEL-LIVE-POSE-20261215T000531Z-physics-frozen-check/`, `captures/OB-C1-WHEEL-LIVE-POSE-20261215T000850Z-unfrozen-validation/`, `captures/OB-P1-PASSIVE-SMOKE-20261215T015845Z/runtime-report.md`. |
| **OB-C1-TRAFFIC-LIVE-EVIDENCE** | P2 / Cycle 2 | Repeat the documented Cotterell and Berlin-Spandau traffic captures at ready-state, 3.5 seconds, and about 60 seconds. Record populations, spawn/despawn, junction/signal and pedestrian observations, scheduled dispatch state, and runtime errors. Owner: map traffic runtime and capture probes. | Requires the map assets and live capture workflow. Use `OpenBusMapTrafficRuntimeProbe` and `OpenBusGameControlApiProbe` where applicable. A traffic capture does not establish player timetable eligibility; any unexercised HOF/trip path stays explicitly unknown. | Partial: both probes pass. A 2026-12-16 repeat succeeded at ready/4 s/60 s on both maps: Berlin-Spandau population 0/48/66, Cotterell 0/74/77; all six captures reached ready with no runtime error. No selected line or dispatch was observed; Cotterell exposed no timetable entries. Counts show population growth but not individual despawns. Signal/junction phase and pedestrian interactions remain unverified. Evidence: `captures/OB-C1-TRAFFIC-LIVE-EVIDENCE-20261216/runtime-report.md` and its linked map-specific capture directories. |
| **OB-C2-SCENERY-LOD-EVIDENCE** | P3 / Cycle 3 | Capture a multi-LOD scenery object while crossing each configured threshold; record visible transitions, missing parts/textures, and renderer errors, including the previously skipped Cotterell parts if present. Owner: map/scenery render path. | Requires a representative installed multi-LOD object and distance-sweep capture. Run `OpenBusDiligentMapSceneryPassProbe`; retain runtime captures because pass-probe success does not prove distance transitions. | Asset identified: `RowOld Small-10_Cotterell` has a 0.2 threshold mapping to 125 m; the probe passes. Runtime capture is blocked because the control API has no arbitrary camera-distance control. Visual transition remains unverified. |
| **OB-C2-MAP-DESCRIPTION-UI** | P2 / Cycle 2 | Verify empty, single-line, and multiline map descriptions in the setup UI: text is retained and readable, wrapping is bounded, and selection is unchanged. Owner: map configuration and startup-menu UI. | Requires the startup menu and representative map configurations. Use the existing map-config/build probes and capture each UI case; add a focused fixture only if the installed maps do not cover the inputs. | Partial: `OpenBusMapConfigProbe` now covers absent, explicitly empty, single-line, and multiline (including blank-line) description parsing. `RenderLoopStartupMenu.cpp` renders non-empty descriptions in a fixed-height 72-pixel child with wrapped text, and the code path does not mutate map selection. Build and CTest pass 1/1. No setup-menu capture was produced, so visual readability, bounded wrapping, and runtime selection stability remain unverified. |
| **OB-C3-MAN-DL05-DISPLAY-CAPTURE** | P1 / Cycle 3 | Verify that a deterministic script-driven value change refreshes a MAN DL05 display without restart or texture replacement. Track authored alignment and background/alpha as separate visual-fidelity evidence. Owner: vehicle display runtime and capture harness. | Requires MAN DL05 assets and a controllable script/display input. Run `OpenBusVehicleDisplayIntegrationProbe` and retain before/after runtime captures. Synthetic-font coverage is not visual vehicle evidence. | Refresh verified: the focused probe passes 1/1. A fixed toggle of the installed `cp_batterietrennschalter_toggle` event changed `main_display_powered` from false to true. Before/after runtime captures show the dashboard change from a blank green screen at 12:10 to the “Willkommen bei MAN” splash after a single 12:11 clock update, without an application restart. Both manifests report capture-ready, powered state, and no runtime error. This verifies an in-place display update, not time-specific content correctness or broader authored alignment, font, background/alpha, or OMSI visual parity. Evidence: `captures/OB-C3-MAN-DL05-DISPLAY-REFRESH-20261216T0105Z/runtime-report.md`; images and manifests are retained under its `job-3` and `job-5` subdirectories. |
| **OB-C3-WEATHER-CAPTURE-MATRIX** | P2 / Cycle 3 | For one pinned map/bus pair, capture clear, fog, rain, and snow by day and night from consistent exterior, driver, and reflection views. Record capture readiness, weather state, runtime errors, precipitation/fog visibility, nightmap transition, and cabin behavior. | Requires a pinned asset revision and deterministic weather/time controls. Run `OpenBusWeatherEnvironmentProbe`, `OpenBusWeatherTransitionProbe`, and `OpenBusSolarLightingProbe`, then retain the runtime manifests and captures. Do not infer native visual parity from probes. | Partial: all three probes pass and eight Berlin-Spandau/MAN DL05 day/night capture jobs succeeded with 48 PNGs and no runtime errors. However, the API-reported precipitation type stayed `0` for all requested cases, other weather state was null or drifting, and no separate reflection view was captured. This run does not verify weather separation, nightmap transitions, or cabin behavior. Evidence: `captures/OB-C3-WEATHER-CAPTURE-MATRIX-20261216T0128Z/runtime-report.md`. |
| **OB-C1-PHYSICS-FINITE-ELAPSED** | P1 / Cycle 1 | Reject non-finite elapsed time before it enters the single-bus fixed-step accumulator; a subsequent valid update must still advance one step. Owner: physics update and stability probe. | Run `OpenBusStabilityProbe`. Full `OpenBus` runtime smoke is a separate Cycle 1 gate. | Implemented and verified: NaN and positive infinity are rejected, then a valid update advances; the focused probe passes. The full `OpenBus` target also built successfully after runtime sessions ended; representative runtime stability remains open. |
| **OB-C1-MAP-RETRY-BUDGET** | P1 / Cycle 1 | Keep each desired collision tile's retry budget bounded despite unrelated geometry-window or vehicle-center changes; discard retry state when the tile leaves the desired collision window. Owner: map collision streamer. | Run `OpenBusMapCollisionStreamerProbe`, including repeat execution. Validate thread ownership and preserve the existing three-attempt terminal failure behavior. | Implemented and verified: focused probe passes 3/3. A separate configured build tree could not regenerate because it required Diligent; `build-review` built and tested the target. Representative map traversal remains open. |
| **OB-C1-PLAYER-TRIP-CANCEL-MATCH** | P1 / Cycle 1 | With “Drive as an additional bus” disabled, match takeover by timetable key, departure time, and profile; cancel only one matching active bus or suppress one matching pending departure, preserving mismatches. Owner: player trip policy and lifecycle probe. | Run the existing `OpenBusMapTrafficRuntimeProbe`; retain selected map/HOF/date behavior independently of AI route construction. | Implemented and verified by the focused runtime probe; the full `OpenBus` target subsequently built. Indistinguishable duplicate departures with the same route, time, and profile remain unresolved. |
| **OB-C1-PLAYER-TRIP-LIVE** | P1 / Cycle 1 | On a pinned map/bus/HOF/date pair, select an eligible timetable line/course, spawn the player trip, and complete or cancel it through the documented lifecycle. Record matching diagnostics and prove eligibility does not require AI route registration. Owner: player timetable and trip lifecycle. | Requires a controllable player-trip selection path and a map/HOF pair with a known matching trip. Use timetable catalog, player lifecycle, and game-control probes plus a retained runtime manifest. | Verified live: on 2026-12-14, Berlin-Spandau/MAN DL05/Spandau 94.hof exposed selectable line 130, course 1, trip 217; the queued selection succeeded and the player-timetable UI showed the active route/trip. The existing “Cancel trip now” action removed the panel with no runtime error. Diagnostics report 129 scheduled/registered routes, 24 courses, 71 HOF routes/172 stops, 36 matched routes with located stops, 33 matched routes with missing stops, 84 without matching sequences, 1 ambiguous line, and 8 with too few stops. AI traffic construction was reported separately; eligibility came from an actual timetable/HOF-selected entry, not AI-route registration. Natural terminus completion and manual driving were not tested; the cancellation path satisfies this card’s lifecycle criterion. Evidence: `captures/OB-C1-PLAYER-TRIP-LIVE-20261214T224620Z-505b9d29/`. |
| **OB-C1-TEST-CONTROL-API** | P1 / Cycle 1 | Add opt-in, bounded loopback commands for player steering/throttle/brake, the fixed engine-key action, the fixed cockpit-key electrical toggle, and selection of a catalog-eligible player trip. Apply queued values only on the game thread; never accept arbitrary script-variable or event access. Owner: game-control API and render-loop command dispatch. | Preserve explicit opt-in, loopback/Host/Origin checks, queue limits, and error reporting. Test finite/range validation, unavailable/ambiguous trip rejection, and game-thread consumption. | Implemented and verified: `toggle_player_cockpit_key` queues a typed command and invokes only `cp_batterietrennschalter_toggle` on the game thread, rejecting paused/unoccupied use and vehicles without the fixed event. `OpenBusGameControlApiProbe` passes and `OpenBus` builds. One runtime invocation changed `main_display_powered` from false to true with no runtime error. Existing code-control review and other focused probes remain passing; no arbitrary script-variable/event access was added. |

**Focused P1 verification:** the combined `build-review` build completed for
`OpenBusGameControlApiProbe`, `OpenBusStabilityProbe`,
`OpenBusPhysicsStressProbe`, `OpenBusMapCollisionStreamerProbe`,
`OpenBusMapTrafficRuntimeProbe`, `OpenBusVehicleDisplayIntegrationProbe`,
`OpenBusCameraMathProbe`, and `OpenBusDiligentMapSceneryPassProbe`.
The matching CTest selection passed **8/8**. The full `OpenBus` target also
built successfully in `build-ninja`. The separate `OpenBusPhysicsProbe`
selection passed **1/1**. This does not replace the Cycle 1 representative
runtime smoke: a passive Berlin-Spandau/MAN DL05 startup reached
`capture_ready=true` with `physics_frozen=false`, `paused=false`, and no
runtime error. It sent no simulation controls and does not verify motion. The
selected-trip live card and powered MAN DL05 display refresh are verified;
dynamic wheel motion and bump evidence remain open. Details:
`captures/OB-P1-PASSIVE-SMOKE-20261215T015845Z/runtime-report.md`.

Runtime evidence is under `captures/OB-C1-TRAFFIC-LIVE-EVIDENCE/` and
`captures/OB-C1-PLAYER-TRIP-LIVE-459ce0b3acca4765b97deaeed55a2484/`. The traffic
folder includes display comparison jobs and an uncommanded initial wheel pose;
those captures do not satisfy the missing interactive controls.

The code-level P1 cards in this wave are complete and the focused probes plus
full application build pass. The opt-in loopback API provides validated
steering/throttle/brake input, the fixed engine-key action, and eligible
catalog trip selection, all applied on the game thread. It now also exposes
the fixed MAN cockpit-key electrical toggle, with no arbitrary event or
variable access. Live player-trip cancellation, post-fix steering response,
and display refresh are verified. Deliberate wheel motion/bump validation
remains open; do not report the P1 set complete until those behaviors have
adequate retained evidence.

Two vehicle-configuration areas remain **evidence blocked**, not ready for
semantics-changing implementation cards: material keyword parity
(`[matl_bumpmap]`, `[matl_envmap]`, `[matl_freetex]`, `[matl_lightmap]`,
`[matl_nightmap]`) and model transform/pass behavior (`[rendertype]`,
`[fixed]`, `[absheight]`). Before changing behavior, obtain representative
asset evidence or an authoritative reference for texture binding, blending,
pass ordering, inheritance, and height semantics. Existing parser or loader
coverage is not evidence for those runtime contracts.

Priority was rechecked against the policy after card acceptance became
concrete: the broad AI traffic lifecycle capture is P2, and the LOD transition
capture is P3 visual-fidelity work. Player timetable eligibility and vehicle
control/display behavior remain P1; do not lower their priority to hide missing
runtime evidence.

The remaining TODO entries still need the same card-level pass. In particular,
Cycle 0 stays open until active items across all sections have an owner,
acceptance condition, dependencies, and an explicit ready/blocked status.

### Cycle 1 — Core runtime stability

**Goal:** protect the source-loading gameplay path and core player experience.

| Swarm lane | Scope | Dependencies and exit evidence |
|---|---|---|
| Physics and wheel contract | TODO sections 1–2: deterministic wheel/suspension bounds, player-bus coupling, ODE/render pose contract. | Focused physics and camera probes; Windows Clang build; representative MAN DL05 and E400 runtime checks where assets are available. Never claim native stability parity from synthetic probes alone. |
| Map streaming and collision | TODO section 6 map loading/collision work: worker preparation, render-thread publication, active-window transitions, collision lifetime and retry behavior. | Existing streaming/collision probes plus a representative map traversal. Keep Diligent resource mutation on the render thread and ODE publication on the owning simulation thread. |
| Player controls and trip selection | TODO sections 5–6: input behavior, HOF matching, player timetable eligibility and cancellation. | Input and lifecycle probes; validate a selected map/HOF/bus/date pair. Player eligibility must remain independent of AI route construction. |

**Cycle gate:** focused probes pass, the `OpenBus` target builds, and at least
one representative map/bus scenario reaches `capture_ready` without an
unexplained error. Any native or asset-specific comparison not run stays
explicitly open.

### Cycle 2 — Map, asset, and traffic correctness

**Goal:** reduce compatibility and lifecycle failures while keeping map and
traffic behavior diagnosable.

| Swarm lane | Scope | Parallel boundary |
|---|---|---|
| Asset dependency closure | TODO section 6, map asset validation/baking prerequisite: supported transitive references, runtime-selected variants, Chrono inputs, parse/access errors, and explicit unsupported findings. | Own the validator, inventory, and related probes. Do not implement the production baker until the readiness criteria in [MAP_BAKING.md](./MAP_BAKING.md) are met. |
| AI traffic and junctions | TODO section 6: connected routes, following, swept footprints, reservations, signal requests, population transitions and articulated AI approximation. | Own map traffic/runtime and traffic probes. Keep native right-of-way and sign semantics blocked where evidence is absent. |
| Timetable and passenger flow | TODO sections 5–6: HOF/timetable matching, passenger paths, schedules and service lifecycle. | Own timetable/passenger files and probes. Pair validation must specify date and HOF; do not infer player-trip failure from AI route availability. |
| Config and corpus audit | TODO sections 5–6: BUS/SCO/CFG keyword classification, malformed input handling, audit diagnostics and representative installed-asset findings. | Work from parser evidence and focused fixtures; do not convert opaque or decomp-dispatch-only records into guessed runtime behavior. |

**Cycle gate:** selected map/HOF and traffic probes pass; asset scans report
their completeness honestly; representative map scenarios finish with
actionable diagnostics. The map corpus is not certified until the full scan is
complete and unresolved findings are classified.

### Cycle 3 — Vehicle, display, weather, and rendering completeness

**Goal:** close implementation gaps in supported vehicle and rendering
features, then collect evidence separately from implementation.

| Swarm lane | Scope | Parallel boundary |
|---|---|---|
| Vehicle configuration/runtime | TODO sections 5 and 7: supported BUS/model keywords, couplings, control transfer, registration and driver/passenger behavior. | Own vehicle configuration/runtime and dedicated probes; coordinate public config types before changes cross into physics or rendering. |
| Materials and dynamic displays | TODO sections 3–4: material items, textures, text displays, illumination, decals and configured visual states. | Own renderer/material/display paths and generated GPU probes. Avoid editing frame-loop orchestration unless assigned to the integration owner. |
| Weather and lighting | TODO lighting/weather development plan: shared weather state, sun inputs, clouds/fog/precipitation, transitions and surface effects. | Own weather domain and shaders/probes where possible. Map-derived coordinates, timezone, native fog semantics, and parity remain gates until evidenced. |
| Humans and audio | TODO sections 5–6: configured human models, passenger/driver animation, sound references and supported spatial/control behavior. | Keep CPU preparation on workers and graphics resource creation on the render thread; use representative map captures for visual claims. |

**Cycle gate:** implementation probes pass and each supported behavior has a
clear runtime acceptance case. Generated GPU tests prove shader invariants, not
installed-asset visual parity; remaining visual/native checks stay in the
release evidence lane.

### Cycle 4 — Optional bake, performance, and platform hardening

**Goal:** add optional acceleration only after it can be safely bypassed, and
measure performance without compromising the authoritative source path.

| Work item | Entry condition | Exit condition |
|---|---|---|
| Map bake builder and runtime cache | Complete dependency closure, supported serializers for all required runtime data, and an explicit schema/capability contract. Until then this is **blocked**, not a parallel implementation target. | Stale, corrupt, missing, unsupported, or interrupted bakes fall back to source loading; no partial archive is published; dynamic/Chrono behavior is preserved. |
| Performance and streaming | Cycle 1 runtime correctness is stable; benchmark inputs and machine/configuration are recorded. | Cold/warm load, stalls, CPU/GPU time, memory/disk use, and visual/collision parity are measured. Keep transparent sorting camera-dependent. |
| Platform/build hardening | Supported compiler/toolchain and CI environment are available. | Windows Clang C++23 build and Linux build/probes pass from documented clean configurations; failures and intentional skips are reported. |

If dependency closure is still incomplete at the start of this cycle, defer the
baker and use the lane for source-loader performance and platform reliability.
Do not weaken the bake readiness gate to meet a calendar date.

### Cycle 5 — Release candidate and evidence closeout

**Goal:** establish what can be released and what remains explicitly
unsupported.

**Work**

- Run the repository-prescribed Windows test script and the Linux probe/build
  checks from clean or known-good build directories.
- Run the agreed map/vehicle/HOF/date/weather scenario matrix and retain
  revision, asset revision, logs, manifests, expected results, and captures.
- Triage all full-corpus audit findings into fixed, valid/optional, unsupported
  with evidence, or blocked. A nonzero audit is not a pass.
- Recheck README and implementation-status documents against actual runtime
  behavior.
- Close or formally defer every checklist item. Moving an item to `[o]`
  requires explicit product approval; otherwise keep it open.

**Release gate:** no unresolved P0 defect; required P1 scenarios pass; all
release claims are backed by their specified evidence; Windows and Linux
verification status is explicit; known unsupported behavior and blockers are
published. Only then may TODO.md's final completion item be resolved.

## Swarm operating model

Use parallel workers for independent, bounded cards—not for multiple agents
editing the same subsystem as an undifferentiated “audit.”

1. **One card, one owner.** Each card names the TODO anchor, success criteria,
   expected files/modules, dependencies, focused tests, runtime evidence, and
   stop condition.
2. **Respect ownership boundaries.** Prefer `physics`, `map`, `config`,
   `assets`, `render`, `scripting`, `audio`, and `app` ownership already
   reflected in the CMake graph. Keep `RenderLoop*.cpp` orchestration-focused.
3. **Isolate concurrent changes.** Use separate branches/worktrees for active
   code swarms. Assign a single integration owner for shared headers, CMake,
   TODO.md, and release documentation. Avoid concurrent edits to those files.
4. **Integrate continuously.** Merge small tested slices during a cycle; do not
   wait for a large end-of-cycle stack. After each merge, run the narrowest
   relevant probe, then the cycle gate.
5. **Evidence is a separate deliverable.** A code worker reports exact tests
   and runtime artifacts; an evidence worker verifies scenario inputs and
   captures. Never use parser/probe success as proof of in-game behavior.
6. **Preserve blockers.** A worker that lacks OMSI runtime/assets or native
   semantic evidence returns the strongest verified result and the exact
   blocker. It does not invent a fallback semantic or mark the item complete.
7. **No broad refactor during feature cycles.** Refactor only when it directly
   unblocks a card or after Cycle 5 has an approved remaining-work list. This
   limits cross-swarm merge conflicts and keeps behavior attributable.

### Standard work-card template

```text
ID / TODO anchor:
Priority:
Outcome and acceptance criteria:
Owner module / allowed file area:
Dependencies:
Focused tests and runtime evidence:
External assets or native evidence required:
Explicit stop condition / blocker:
```

## Initial sequencing decision

Start with Cycle 0, then launch Cycle 1 lanes in parallel only after ownership
and acceptance cards are agreed. Keep safe overtaking/lane changes blocked until
lane identity, overtaking-prohibition semantics, and conservative sight-line
conditions are represented and tested. Keep map baking blocked until dependency
closure and serializer readiness pass their documented gate. These are not
release-cycle shortcuts; they are correctness constraints already recorded in
TODO.md.
