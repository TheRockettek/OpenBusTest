# OMSI 2 / OpenBus compatibility matrix

This document is the OpenBus-side crosswalk to the locally investigated OMSI
2.2.032 target. It records the current implementation surface, the evidence
available for each feature family, and known validation limits. It is not a
claim of full OMSI compatibility.

The native side is summarized in the
[OMSI feature inventory](../../OMSIDecomp/docs/feature-inventory.md) and its
linked domain references. This matrix intentionally contains no native
function names or addresses. OpenBus source/test details remain in the
implementation-status documents and the [root implementation summary](../README.md).

## How to read the result

| Result | Interpretation |
|---|---|
| **Partial overlap** | Related behavior exists in both projects, but the complete contract or a same-input result has not been verified. |
| **Intentional divergence** | The AI and lighting behavior boundaries below allow specified runtime algorithms and outputs to differ. Shared supported input/configuration behavior remains in scope; this is not a blanket exemption for every behavior in either subsystem. |
| **Unsupported / absent** | The reviewed OpenBus implementation documents this behavior or input as unimplemented. |
| **Not comparable** | Evidence or an equivalent implementation surface is insufficient for a meaningful comparison. |
| **Bounded match** | Requires equivalent inputs and observable results from both implementations. No subsystem-wide bounded match is certified here. |

OpenBus probes are implementation regression evidence only. They are not
native-parity evidence unless a test compares against an explicit OMSI
observation or fixture.

## Intentional divergence boundaries

These are operational boundaries inferred from the user's direction that AI
and lighting may differ intentionally. No feature-by-feature exception list or
native runtime comparison was supplied, so these boundaries exempt only the
following outcomes from OMSI parity requirements:

- **AI:** OpenBus may use different route-choice, spawn placement/timing,
  speed/following, traffic negotiation, recovery, and retirement algorithms;
  resulting actor paths and motion need not match OMSI. Supported configuration
  parsing, map connectivity, timetable inputs, and traffic-rule inputs are not
  exempt from implementation validation or documentation.
- **Lighting:** OpenBus may use a different lighting/shading model, light
  selection, illumination values, shadowing, and final rendered pixels.
  Supported asset/configuration parsing and the renderer's correct use of
  those inputs remain in scope; pixel equivalence with OMSI is not required.

This boundary is provisional and may be narrowed by a later feature-level
allowlist. It does not certify native behavior, exclude unsupported-input
documentation, or close the remaining static and runtime audits.

## Feature-family crosswalk

| Feature family | Native evidence boundary | OpenBus implementation and evidence | Result |
|---|---|---|---|
| Executable lifecycle, UI, and input | Startup, UI, and selected input/message paths are only partly documented; no controlled native run was performed. | Startup/menu, render loop, input, and opt-in [game control HTTP API](GAME_CONTROL_HTTP_API.md) exist. | **Not comparable** — no paired native state-transition run. |
| Map selection, global map configuration, and world coordinates | Global records and coordinate conversion have bounded static findings; exact runtime policy remains incomplete. | Map configuration and world-coordinate layouts are partially implemented. OpenBus uses a continuous map-specific fixed-grid approximation rather than a proven native-equivalent transform; see [map status](IMPLEMENTATION_STATUS_MAP.md). | **Partial overlap** — coordinate and default-policy parity is unverified. |
| Tile loading, streaming, and origin transforms | Tile parsing and selected transform/rebasing paths are documented for bounded cases. | Active-window tile streaming and tile-local resource eviction are implemented. Map-wide indexing runs on asset workers but startup waits for it; the setup menu prepares its initial window asynchronously, while direct-spawn startup waits synchronously for its initial window and collision neighborhood. | **Partial overlap** — no matched streaming trace. |
| Terrain and water | Selected sidecar formats, readers, and geometry paths are documented; complete native visual behavior is not. | Terrain/water geometry, texture, and collision paths are implemented for a subset; see [map status](IMPLEMENTATION_STATUS_MAP.md). | **Partial overlap** — parser probes do not establish native visual parity. |
| Scenery, attachments, roads, splines, and map objects | Several native record families and load paths are known, with attachment/profile gaps. | Static scenery, selected attachments, roads, splines, materials, and collision are active; see [scenery status](IMPLEMENTATION_STATUS_SCENERY.md) and [map status](IMPLEMENTATION_STATUS_MAP.md). | **Partial overlap** — content and visual/contact parity remain open. |
| Passenger path points, links, and onboard walking | Path records and bounded adjacency traversal are known; point identity and some consumers remain unresolved. | Passenger routes, service queues, boarding/alighting, and cabin walking work for supported cases; see [passenger flow status](PASSENGER_FLOW_IMPLEMENTATION.md). | **Partial overlap** — no matched route fixture or complete lifecycle comparison. |
| Signal-route config and traffic-signal runtime | SCO signal timing and selected signal-route configuration paths are documented; complete route-graph semantics remain open. | SCO timing and actor stop behavior exist. An equivalent `signalroutes.cfg` parser/route graph is not established. | **Partial overlap / unsupported input** — SCO overlap exists, route-graph parity does not. |
| Road traffic network, stops, and route infrastructure | Native graph, stop, and route behavior is only partly classified. | Scheduled/unscheduled routes, path rules, stop handling, and streamed traffic are active; see [map status](IMPLEMENTATION_STATUS_MAP.md). | **Partial overlap** — not all native graph records or transitions are represented. |
| Vehicle catalog and configuration | Catalog enumeration is separate from the vehicle-specific parser; selected-file dispatch and defaults remain unresolved. Native configuration includes axle, braking, model, and coupling records, with parser-to-runtime links known only in bounded cases. | Core MAN DL05 and E400 paths are implemented; selected axle and type-1 articulation inputs are consumed. `[couple_front]` is metadata-only, while AI braking/category records and several BUS/model records are unsupported or partial. See [BUS status](IMPLEMENTATION_STATUS_BUS.md). | **Partial overlap** — record-specific support; no selected-file parity fixture. |
| Vehicle physics and controls | Selected configuration-to-runtime paths are known; complete native dynamics/control semantics are not. | Fixed-step ODE and per-wheel physics are active; broader tuning remains incomplete. | **Not comparable** — no equivalent native measurements. |
| AI vehicles, route choice, and traffic operation | Scheduled and unscheduled creation are statically bounded. `[AIPriorityScheduled]` controls an ordered pass over schedule-record priority bytes; `[useLowAIList]` selects between standard and low AI-list file variants. Global road/passenger curves have bounded time interpolation and target consumers; equal adjacent global timestamps produce the mean of their values. Native `[AIPassFactor]` (default 100) scales passenger-curve results along with group/state factors. Native `[AIMaxCountRandom]` scales the road curve into per-group target factors; its absent-tag default remains unverified. Native `unsched_trafficdens.txt` entries match existing unscheduled vehicle groups by name and store a group factor; day masks feed weekday, Saturday, and Sunday curves, with exact-date holidays selecting the Sunday curve. The selected curve is scaled into a per-group target factor. Omitted-mask behavior and first-populated-class ordering are statically established; the group-factor effect on actor counts and the complete lifecycle remain unresolved. | OpenBus has scheduled-bus and unscheduled-road-traffic populations, lane/path-rule filtering, following, signal blocking, and junction reservations. It parses `unsched_trafficdens.txt`, matches group names to configured AI groups, applies the group factor to density-based selection weights, and uses masks 1/2/4 for weekday/Saturday/Sunday classes. Points without a preceding `[set_day_of_week]` are ignored, explicit mask zero fills still-empty classes, and the first non-empty matching curve wins per class, matching the static native trace. Exact-date `[holiday]` records in `Holidays.txt` now select the Sunday class; date-range `[holidays]` records are diagnosed but unapplied. `OpenBusMapUnscheduledTrafficDensityProbe` covers mask precedence and exact-date holiday behavior. Global road/passenger curves now average equal-time adjacent points in the runtime path; endpoint flag behavior remains provisional. OpenBus parses `[AIPassFactor]` (neutral default 100) and scales passenger curves before fixed-base initial/live target sizing and maximum-pool reservation; it similarly applies `[AIMaxCountRandom]` (OpenBus neutral default 100) to the selected global/group road-density target and startup-pool reservation. Native passenger group/state membership and seat-reservation behavior remain unsupported, as do exact group-factor semantics. Human target changes use a preallocated actor pool. It implements a bounded `[useLowAIList]` filename preference and `[AIPriorityScheduled]` filtering/ordering subset for scheduled road buses; Chrono/source-file scope and exact native allocation remain unverified. See [configuration gaps](UNIMPLEMENTED_CONFIGURATION_KEYWORDS.md) and [map status](IMPLEMENTATION_STATUS_MAP.md). | **Intentional divergence with input gaps** — route/spawn/traffic-decision algorithms and motion may differ; supported schedule inputs remain in scope. |
| Human configuration, pedestrians, and passengers | Human parser fields and selected passenger state paths are documented, but end-to-end behavior is partial. | Human models, pedestrian traffic, passenger queues, and scheduled service are active for a subset. See [map status](IMPLEMENTATION_STATUS_MAP.md) and [passenger flow](PASSENGER_FLOW_IMPLEMENTATION.md). | **Partial overlap** — full content, animation, and service parity is unverified. |
| Ticketing, fares, and passenger service | Ticket configuration and selected event/callback paths are bounded; complete fare/service behavior is not established. | Selected ticket-pack data and passenger ticket/service paths exist; complete native trigger and fare coverage is not demonstrated. | **Partial overlap** — no complete event comparison. |
| Timetables, lines, trips, and stations | Selected parser and dispatch behavior is known; full allocation and runtime lifecycle remain open. | Station-based route construction, scheduled buses, and passenger service work for supported cases. | **Partial overlap** — route subset only; native equivalence is unverified. |
| HOF parsing, IBIS, and destination displays | HOF discovery/parsing is traced for bounded records; selector and display consumers remain unresolved. | HOF association data is used in selected map/vehicle configuration paths; end-to-end IBIS/display behavior is not established. | **Partial overlap / not comparable** — data association does not establish display behavior. |
| Scripting, variables, events, and script textures | Native parser, event, and selected runtime paths are documented; full language/callback behavior is partial. | Native OSC and opt-in Lua backends support a subset of vehicle and scenery scripts and textures; see [BUS status](IMPLEMENTATION_STATUS_BUS.md). | **Partial overlap** — language and event semantics need paired fixtures. |
| Models, meshes, materials, animation, and visibility | Native format and selected loader paths are partly documented; complete material/animation semantics are not. | O3D and selected DirectX mesh/material paths, LOD, visibility, and scripted surfaces are active. | **Partial overlap** — supported formats and visual results are not fully compared. |
| Lighting, weather effects, particles, and smoke | Native effect semantics remain at inventory or partial-trace level. | OpenBus has its own material/night lighting, cloud, and precipitation implementation. See [scenery status](IMPLEMENTATION_STATUS_SCENERY.md) and [root status](../README.md). | **Intentional divergence** — lighting algorithms and rendered output may differ; supported asset/configuration handling remains in scope and no native pixel parity is claimed. |
| Sound and voices | Configuration parsing, trigger matching, and selected dispatch paths are bounded; native playback was not observed. | WAV playback, trigger aliases, spatial sources, and selected CFG controls are active; see [audio status](IMPLEMENTATION_STATUS_AUDIO.md). | **Partial overlap** — unknown triggers and complete native event/audio semantics remain open. |
| Weather, sky, solar time, and environment | Selected weather readers/data paths are documented; the full visual/runtime model is not. | Presets, METAR variables, approximate fog, clouds, precipitation, snow, and road-weather effects are active; some schedules/effects are absent. | **Partial overlap** — shared concepts, not equivalent outputs. |
| Cameras, viewpoints, and navigation | Camera/viewpoint behavior is only partly inventoried. | Camera math and selected view behavior exist; complete native modes and controls are not demonstrated. | **Not comparable** — no matched camera-transition fixture. |
| Editor, authoring, map save, and compatibility | These native feature families remain partial. | No end-to-end OpenBus editor/authoring comparison was demonstrated by the reviewed implementation references. | **Not comparable** — assess each surface before classifying it as absent. |
| Situation save/load, tutorials, and quicksave | Native formats and state transitions remain partial. | No equivalent save/tutorial lifecycle was demonstrated by the reviewed implementation references. | **Not comparable** — persistence and tutorial behavior need an explicit inventory and fixtures. |
| External/platform integrations and diagnostics | Selected native integration/diagnostic paths are documented; coverage is incomplete. | OpenBus logging and opt-in game-control diagnostics exist; these are not evidence of native integration parity. | **Not comparable** — integration surfaces and failure paths differ. |
| Content formats, paths, and compatibility | Many file families/parser owners are inventoried; full format and path semantics remain open. | OpenBus supports a selected OMSI-oriented format subset and records known keyword gaps in the [configuration gap index](UNIMPLEMENTED_CONFIGURATION_KEYWORDS.md). | **Partial overlap** — support is record- and format-specific. |

## Regression validation snapshot

The Windows x64 Ninja `check-probes` suite passed all 136 registered tests
after the latest vehicle-parser changes; the configured
`OpenBusLoggerProbe.write-failure` test was skipped.
`OpenBusDiligentFrameRendererProbe` and `OpenBusDiligentVulkanProbe` both pass.

The continued Diligent validation restored the renderer's canonical color,
motion-vector, and validity formats and exercised invalid history, behind-
camera previous positions, skinned motion, and MSAA resolves with partial
coverage. Stale fixtures were corrected for reverse-Z depth ordering, and the
MSAA regression now checks nearest-sample motion, validity, depth, and optional
linear depth. These results validate OpenBus implementation and test behavior;
they are not matched observations of native OMSI.

The vehicle parser consumes and retains the known `[friendlyname_inv]` and
`[couple_front]` payloads as metadata without claiming runtime behavior. The
focused `OpenBusVehicleConfigProbe` verifies valid retention and malformed
record recovery; it and the full suite pass after this change.

Additional focused checks in the existing `build-ninja` tree passed 15/15
AI-traffic, worker, junction, queue, and articulated-traffic tests, and 4/4
vehicle-configuration tests. These are OpenBus-only regressions; native AI
density and vehicle-dispatch consumers remain unresolved.

Read-only checks found no OMSI profile in the standard Documents paths or the
installation's `Profiles` directory. OMSI was not run without a verified
disposable profile, so this audit has no matched native/OpenBus runtime,
physics, timing, audio, or visual observations.

## Implementation order

1. Preserve parser synchronization and authored payloads when the native
   record arity is known. Current `[friendlyname_inv]` and `[couple_front]`
   support is metadata-only; it does not imply native runtime behavior.
2. Implement behavior-bearing gaps only after the native field consumer,
   defaults, units, ordering, and failure behavior are sufficiently understood.
   The remaining vehicle coupling and AI-parameter gaps are not ready for
   speculative runtime wiring.
3. Perform native/OpenBus runtime comparisons only after a controlled
   disposable profile and matched fixtures are available.

## Follow-up

The parity backlog in
[`decomp-investigation/OMSI_BEHAVIORAL_PARITY_TODO.md`](../decomp-investigation/OMSI_BEHAVIORAL_PARITY_TODO.md)
tracks the work that remains. In particular:

1. Use controlled, isolated OMSI and OpenBus profiles to compare shared
   fixtures before upgrading any row to a parity match.
2. Resolve remaining native field/consumer semantics before implementing
   behavior-bearing vehicle gaps such as front coupling, bogies, and AI braking.
3. Continue feature-by-feature implementation after documenting each behavior
   and its validation fixture.

The Diligent motion-rendering implementation and its regression fixtures were
updated during this continued validation pass. No native OMSI parity claim
follows from the OpenBus-only test results.
