# OpenBus Code Review

**Review date:** 2026-10-25
**Scope:** First-party C++ architecture and hot paths: application timing/input, physics,
map parsing/placement/collision/rendering, vehicle and texture loading, script runtime,
renderer state/resource ownership, CMake/presets, regression probes, helper scripts, and
support documentation. The review snapshot included the then-current working-tree changes and
contained 151 first-party C++ source/header files. Third-party internals and generated source
were excluded. This is not an exhaustive audit of every asset format or a certification of
OMSI compatibility.

## Executive summary

This review records unresolved implementation defects, compatibility limitations, and
architectural/performance risks. The original Windows Clang Release `build-ninja` full-suite run passed all **64 of 64**
configured CTest probes, including both traffic-light rendering variants and the asynchronous
DXT5 fallback probe. That baseline predates the implementation changes summarized below and
does not validate them.

The highest-priority remaining work is:

| Priority | Area | Main risk / next action |
| --- | --- | --- |
| Medium | Collision-streaming latency | Terrain/road/scenery mesh preparation is asynchronous, but ODE insertion/removal remains on the simulation thread and may still stall; measure publication and contact readiness. |
| Medium | Texture fallback validation | DXT5 fallback decoding is asynchronous and has a worker-level regression probe; GL upload behavior and driver performance remain unverified. |
| Medium | Memory residency | Some long-lived vehicle, decoded-texture, and path caches still have no byte-based residency policy; inactive map scenery/terrain resources are now evicted with the active window. |
| Medium | Map scalability | Tile/terrain and scenery/model configuration parsing run on workers, but render-thread publication remains synchronous; inactive tile resources are evicted while map-wide placement/attachment indexes remain resident. |
| Medium | Build verification | Clean Linux validation remains outstanding. |

Findings below distinguish confirmed defects from architectural scaling risks. The full
configured CTest suite includes material-rendering and compute-culling GPU probes and a
synthetic two-window map-streaming GL probe, but no full-application/in-game streaming test,
Linux build, sanitizer run, fresh benchmark, GPU timing study, or memory profile was performed.
No speedup percentages or measured hitch durations are claimed.

## Current issues

### High priority

#### 1. Non-Windows Lua linkage has not been validated

**Location:** `CMakeLists.txt` (`OpenBusLua` imported target and post-build copy).

Non-Windows builds locate a system `lua5.1` or `lua51` library, but no Linux
configure/build/test was run in this review. The native Lua headers/library pairing and the
advertised Linux build path therefore remain unverified.

**Follow-up:** Validate the native Lua headers/library pairing with a clean Linux configure,
build, and CTest run.

## Compatibility limitations

### OMSI system macros with safe fallback behavior

`ScriptRuntime` still registers fallback handlers for several HOF/route, timetable,
passenger, ticket, depot, arrival-board, and ground-height queries. They return safe numeric,
index, or string defaults rather than consulting route, timetable, passenger, or world data.

**Locations:** `src/scripting/ScriptRuntime.cpp` (`safeNumericLookup`, `safeMissingIndex`,
`safeStringLookup`, `safeGetHeightAbovePoint`, `safeTicketName`, `safeArrivalString`, and
`safeArrivalTime`; system-macro registrations).

Scripts that depend on those data sources will not yet reproduce OMSI behavior. Keep these
fallbacks explicit and add focused tests when the underlying data models are implemented;
do not substitute guessed values.

### Approximate script text helpers

Script texture drawing and text-texture generation are present, but `getfontindex` returns a
constant and `textlength` uses a fixed-width byte-based estimate rather than font metrics.
These are compatibility limitations, not renderer safety defects.

**Location:** `src/scripting/ScriptRuntime.cpp` (`safeFontIndex`, `safeTextLength`).

## Performance and future-change findings

### P1. High: Collision preparation is asynchronous, but ODE publication remains synchronous

**Locations:** `src/map/collision/MapCollisionStreamer.cpp:51–89`; `src/map/collision/MapCollisionBuilder.cpp`
(`buildMapRoadCollisionImpl`, `readSceneryCollisionMeshes`); `src/app/main.cpp`
(streamer updates between physics and drawing in both loops).

`MapCollisionStreamer` now schedules terrain reads, tile/config parsing, and road/scenery mesh
construction on a CPU worker. Results are accepted only while their tile still has resident
render geometry and is in the vehicle's load neighborhood. ODE geometry creation/removal stays
on the simulation thread, with at most one completed tile published per update. The initial
collision neighborhood is explicitly warmed before gameplay, so startup still waits. The
builder's profile/terrain caches are recreated for each selected tile. Each ordinary scenery
placement rereads its SCO/model configuration and parses declared collision O3Ds; repeated
placements do not share an asset-level collider cache. Rendering loads its own source data.

The one-tile load neighborhood / two-tile unload hysteresis limits active collision residency,
and collision is restricted to tiles with uploaded render geometry. These bounds limit residency,
not all frame-thread work: ODE publication/removal can still be expensive, and one-tile lookahead
cannot guarantee readiness for fast travel or worker delays. If preparation falls behind,
temporary contact gaps are possible. This is an architectural risk, not a measured hitch duration.

**Recommendation:** Measure build time, ODE publication cost, and p95/p99 frame time. Add
shared immutable asset-local collision caches and explicit readiness for the bus's reachable/
swept volume, not just its current tile. Define safe behavior for teleports and worker failures.
Test travel in both directions, re-entry, negative coordinates, rapid center changes, and contact
continuity; consider moving the entire ODE world to a dedicated owner thread if publication is
still costly.

### P2. Medium: Partially asynchronous tile activation and retained map state limit larger-map scalability

**Locations:** `src/render/map/MapRenderer.cpp` (`updateStreaming`);
`src/render/map/MapSceneLoader.cpp` (`loadActiveTiles`); `MapRenderer::Impl` resource vectors.

Map-wide placement/traffic indexing, map-tile file parsing, terrain-file parsing, and terrain
vertex/index construction run on the asset worker pool. The start menu now remains open while the
initial window is prepared/published and exits only when that window is ready; OpenGL publication
remains on the context-owning thread. Later tile activation polls worker jobs, retains the old
active window until the requested window is ready, prioritizes jobs near the requested center,
caps pending tile decode/preparation
jobs, and limits terrain uploads and scene-tile publication to one tile of each per frame. Map and
terrain decoding overlap. Scenery and model configuration parsing is also scheduled on workers
before publication, with at most eight unique asset-preparation jobs shared across tile requests
and eight road-geometry jobs outstanding per tile window. Assets referenced by multiple active
tiles reuse the same in-flight preparation result. Attached-object parent assets are included.
Scenery O3D/X files are parsed and expanded into material-group vertex data in those jobs, and
tree/material/transmap/free-texture paths are resolved and captured there instead of redoing
filesystem lookup during publication. Road
profile tessellation
and mesh construction, plus water-sidecar parsing and surface geometry, also run on workers from
tile/profile snapshots. Prepared configuration and geometry results plus placement state are
consumed on the renderer thread. Work already queued for a tile
that leaves the requested window cannot be cancelled, but its results are discarded when
harvested. OpenGL publication remains on the renderer thread. Scenery material interpretation,
batch descriptor construction, bounding-radius calculation, and tree-preview geometry now run
during worker preparation; descriptors reference the already prepared mesh vertices without
duplicating them. Streamed road-buffer publication is limited to four batches per frame, and the
old active window remains until pending road batches drain; initial-load publication still waits
synchronously. Scenery/terrain texture binding and creation, GPU uploads, and scene-tile
publication remain synchronous during streaming. Base ground-texture decoding now runs on
workers concurrently with map-wide indexing, active terrain worker results include decoded
ground-layer, detail, and mask images, and scenery- and road-referenced image decoding is
performed during worker preparation. Cross-tile spline-attachment parent records are prepared
during map indexing and reused as immutable snapshots, avoiding synchronous parent-tile rereads.
Background tile parsing, terrain, and road-preparation exceptions now include stage/file context,
preserve the old active window, and retry up to three times with backoff. Retry exhaustion is
reported; a later request after leaving the active window resets it. Initial-load errors still
fail fast. Thrown scenery/model worker-preparation errors now use the same bounded retry policy;
failed shared futures are not cached as successful assets. Non-throwing parser diagnostics and
individual mesh parse failures remain handled as skipped/partial scenery rather than retried.
Boundary stalls therefore remain possible.
Inactive terrain buffers, scenery chunks, unused scenery batches, and scenery configuration/runtime
caches are now evicted after the replacement window is ready. Parsed records for up to eight tiles
nearest the initial spawn are retained for first-window reuse; global placement/attachment indexes
remain resident for cross-tile resolution. A placement's runtime and mutable script variables are
reset when its owner tile leaves the window, so re-entry starts a fresh script lifecycle. Obsolete
pending requests are discarded when their tiles leave the desired window. Collision CPU
preparation is asynchronous, but ODE publication/removal remains on the simulation thread. These
are scaling risks; no current boundary hitch duration or memory-growth rate was measured.

**Remaining recommendation:** Keep map-wide data needed for cross-tile resolution while measuring
boundary-frame latency and CPU/GPU residency on a repeatable route. Add a GL-context integration
smoke test and in-game visual/contact validation; continue bounding long-lived caches outside the
tile-local streaming lifecycle.

`MapRenderer::updateScripts()` now initializes and ticks scenery runtimes only when their owner
tile is active; each placement keeps independent mutable state, and native compiled programs are
already cached. Camera-frustum rejection does not pause scripts within active tiles: a script
can control `[visible]` or shared variables and needs a defined sleep/wake policy before
camera-based suspension is safe. Attribute cost by active runtime count and script before
changing cadence or timer semantics.

### P3. Medium: Asset caches have no explicit byte budget or reload generation

**Locations:** `src/render/AssetRequestManager.cpp` (`requestObj`, `loadTextureRequest`, tracking,
destructor); `src/app/vehicle/VehicleDefinition.cpp`, `src/app/vehicle/VehicleTextures.cpp`;
`src/scripting/ScriptRuntimeImpl.cpp` (`cachedNativeProgram`).

`parsedObjCache_` retains completed futures and their source mesh data for the manager's
lifetime. Texture requests and `decodedTextureCache_` strongly retain decoded/compressed
payloads after upload; tracked vehicle GL textures/buffers are released only when the manager
is destroyed. Parsed source arrays, expanded render vertices, and GPU buffers can therefore
remain resident together. Texture upload now reads cached images by const reference and only
allocates a second RGBA buffer when downscaling is requested.

Path-only process/static caches for definitions, script programs, and texture resolution
also have no change-generation invalidation. Missing-file results can remain cached after
an asset appears. This matters when adding vehicle unload/reload, map switching, an editor,
or long-running content browsing. It is retained residency by design, not a demonstrated
current leak or measured out-of-memory failure. `Batch::SharedVertices` already shares the
large CPU vertex vectors across identical vehicles; copying `displayLists` is **not** evidence
that every AI instance deep-copies its whole mesh.

**Recommendation:** Account separately for unique decoded CPU bytes, render CPU bytes,
in-flight staging, and GPU bytes. Define pinned users plus byte-based eviction, asset-generation
keys, and owner-thread deferred GPU deletion before adding removal/hot reload. Drop obsolete
source payloads only when all required consumers have finished; preserve CPU data used for
picking/transparency or replace it with an appropriate compact representation. Avoid clearing
shared payloads while workers/users still depend on them. Test load/unload/reload and
shared-resource lifetimes under a small budget.

### P4. Medium: DXT5 fallback upload lacks GL-context validation

**Locations:** `src/app/vehicle/VehicleTextures.cpp` (compressed-texture fallback);
vehicle base/material/environment/auxiliary texture upload paths.

There is no GL-context test that exercises both supported and unsupported DXT5 upload paths or
verifies driver-specific error behavior.

**Recommendation:** Add a GL-context fallback integration test where practical and compare
supported/unsupported driver behavior. Measure render-thread upload cost separately from decode
cost.

### P5. Medium: Rendered scenery and collision use different placement semantics

**Locations:** `src/map/collision/MapCollisionBuilder.cpp` (`tile.sceneryObjects` loop,
`transformSceneryVertex`); `src/render/map/MapSceneTiles.cpp`
(`resolveMapSceneryPlacement`, `applyTerrainAlignment`, attached-object and spline-attachment
loops).

Rendering composes ordinary/attached/spline-attached placements and can apply a terrain-normal
orientation matrix. Collision construction considers ordinary `sceneryObjects` only and
reconstructs an Euler transform without that alignment. An aligned ordinary object with an
authored collision mesh can consequently be rendered and collided at different orientations;
attached/repeated objects do not receive the same authored-collider processing. These are
confirmed implementation differences, not a claim of complete OMSI placement support.

**Recommendation:** Generate a shared CPU placed-scene representation with stable IDs,
resolved world transforms, asset/collision flags, and dependency revisions. Consume it from
both renderer and collision preparation, leaving winding/backend conversion explicit. Until
parity is implemented, document/diagnose unsupported collider placement types. Add fixtures
for sloped terrain, `[absheight]`, nested anchors, and spline repeaters that compare rendered
and collision world vertices, plus contact tests where support is promised.

## Maintainability findings

### M1. Medium: Runtime orchestration still lacks isolated scene seams

**Locations:** `src/app/runtime/RenderLoop*.cpp`, `src/app/vehicle/Vehicle*.cpp`,
`src/render/map/MapRenderer*.cpp`, and `src/render/map/MapScene*.cpp`.

The former monolithic translation units have been split across render-loop, vehicle, and map
files, reducing file-level coupling. The application still owns cross-cutting input, script
scheduling, simulation, rendering, sound, capture, and lifecycle coordination, while map
scene preparation, placement resolution, script setup, and GL publication cross several
components. Vehicle dynamic-texture refresh skips unchanged snapshots, but changed snapshots
are not coalesced across batches and views.

**Recommendation:** Extract behavior-preserving CPU scene-preparation and context-owned
renderer/resource interfaces with explicit ownership/thread contracts and focused tests.
Coalesce changed texture snapshots where it is safe. Avoid a broad rewrite or premature
ECS/backend migration.

## Validation scope

The recorded Windows Clang Release `build-ninja` build succeeded. The latest
`ctest --test-dir build-ninja --output-on-failure -j 1` run passed **64 of 64** tests. A clean
configure and fresh target build succeeded, but its GLFW probe did not complete within the
available wait. This does not include a Linux build, sanitizer run, loading/render benchmark,
or memory profile. The focused GPU probes do not validate full application/map-streaming
behavior, live in-game contact/render parity, driver-specific DXT5 fallback behavior, or
acceptable frame latency.

## Follow-up maintainability review

**Review date:** 2026-12-26
**Scope:** Additional project-wide refactoring opportunities in the current working-tree
snapshot. These are structural observations and recommendations, not confirmed runtime defects.
The worktree contains uncommitted temporal-upscaling and graphics-preference changes; this
review did not modify or validate those changes.

### R1. High: Application entry point still owns too many startup and runtime workflows

**Location:** `src/app/main.cpp:133` (`main`), through the rest of the file.

The translation unit is about 2,750 lines, with `main` beginning at line 133 and spanning most of
the file. It handles option/environment parsing, asset and map startup, renderer setup, simulation
creation, benchmark/capture modes, the main loop, and shutdown/error paths. The
size makes it difficult to reason about lifecycle ordering and to test individual flows without
starting the full application. Several helper functions near the top of the file also describe
reusable placement and benchmark formatting rather than entry-point policy.

**Recommendation:** Extract small value types and pure parsing functions for startup options,
then move setup and mode-specific workflows behind named functions or an application/bootstrap
object. Keep `main` responsible for choosing the mode and translating top-level failures into
exit status. Introduce seams incrementally around resource ownership and shutdown ordering;
avoid moving the whole function in one pass.

### R2. High: Scene update and drawing remain bundled across unrelated responsibilities

**Location:** `src/app/runtime/RenderLoopScene.cpp:104` and `:244`.

The file is 2,611 lines. `drawDiligentScene` spans scene asset preparation, frame timing,
lighting and shadow scheduling, mouse interaction, map scenery updates, vehicle/human/passenger
presentation, and final pass submission. These concerns have different inputs and update
cadences, so changes to one feature require navigating a large method and its shared
`RenderLoop` state.

**Recommendation:** First extract frame-local data preparation into explicit input/output
structures (vehicle draw state, human draw state, lighting/shadow work, and interaction state).
Then move independent schedulers/presentation builders behind focused helpers with narrow
interfaces. Preserve the renderer/context owner on the calling thread and make phase ordering
explicit; do not split solely by line count.

### R3. Medium: Map traffic runtime files aggregate multiple domain stages

**Locations:** `src/map/traffic/driving/MapTrafficDrivingRuntime.cpp` (about 3,000 lines),
`src/map/traffic/MapTrafficRouteRuntime.cpp` (about 300 lines), and
`src/map/traffic/MapTrafficRuntime.h`.

The traffic implementation has already been divided from the original map runtime, but the
remaining files still cover several stages. Articulated footprints, clearance, and route sample
checks and route sampling now live under `src/map/traffic/geometry/`, signal approach/control
logic lives under `src/map/traffic/signals/`, passenger journeys and placement live under
`src/map/traffic/passengers/`, path rules live under `src/map/traffic/rules/`, and timetable
matching and schedule allocation live under `src/map/traffic/timetable/`. Route and lane network
indexing now live under `src/map/traffic/network/`; lane timetable lookup and spawn selection have
moved into their own folders, and the route runtime is down to about 300 lines. Obstacle movement,
entry policy, and speed policy have also moved under `src/map/traffic/driving/`. The central
driving update still coordinates braking, following, crossing/junction reservation, and movement. The public
header also exposes a large set of actor, route, lane, and passenger types together. That breadth
increases compile coupling and makes it harder to identify which invariants each stage owns.

**Recommendation:** Continue separating the driving update’s internal stages where they can take
narrow inputs and return explicit decisions. Keep shared records in the public header only when
callers need them; put stage-specific state and helpers in private headers or implementation types.

### R4. Medium: Asset validation still centralizes unrelated validation pipelines

**Location:** `src/map/validation/MapAssetValidation.cpp` (about 1,020 lines), alongside the existing
`MapAssetValidation*` translation units.

Model/material/mesh validation is under `validation/models/`; scenery, human, vehicle, train,
spline, timetable, tile-placement, tile-sidecar, and inventory validators now have separate source
files in the matching `validation/` subfolders. Shared diagnostic helpers live in the validation support
translation unit. The remaining main file coordinates base tile placement and Chrono scenario discovery, where
caches, cancellation, and placement state are shared across stages. Chrono tile and combination
checks now live in `validation/chrono/MapAssetValidationChrono.cpp`; the base map and scenario
discovery orchestration remain in the main file.

**Recommendation:** Continue reducing the coordinator through explicit context objects for shared
caches and cancellation. Preserve stable diagnostic ordering where users or scripts rely on it.

### R5. Medium: Embedded shader and pipeline definitions make renderer edits costly to navigate

**Location:** `src/render/diligent/DiligentTexturedMesh.cpp` (3,336 lines).

The file contains multiple vertex/pixel shader declarations as well as C++ pipeline setup and
draw support for textured meshes, vehicle palettes, skinning, and scenery instancing. Shader
source is necessarily verbose, but keeping all shader families and their binding/setup logic in
one translation unit obscures which resources and layouts belong to each pipeline and increases
the cost of isolated shader changes.

**Recommendation:** Separate shader-family declarations from pipeline construction, or group
each pipeline family into its own implementation file with a small shared resource/layout layer.
Keep shader inputs and constant-buffer layouts adjacent or generated from one source of truth;
add focused compile/render probes when changing resource bindings.

### R6. Low: Build and probe registration can be easier to navigate by subsystem

**Locations:** `src/CMakeLists.txt` (641 lines), `tests/CMakeLists.txt` (515 lines), and the
root `CMakeLists.txt`.

Module and probe registration is explicit, which helps reveal dependencies, but the two long
CMake files mix dependency discovery, module source inventories, platform conditions, generated
inputs, and probe-specific compile variants. As the project grows, it becomes harder to see the
build graph for one subsystem and easier for test-only source overrides to diverge from the
production target they intend to exercise.

**Recommendation:** Move subsystem module registration and probe registration into small
included CMake files while keeping shared target helpers centralized. Document exceptions where
a probe deliberately compiles a production source with test hooks or different definitions.
Where feasible, prefer linking the production module and injecting behavior through narrow test
interfaces over recompiling individual implementation files.

### R7. Medium: The general map loader still owns separate map configuration domains

**Location:** `src/map/MapConfigLoader.cpp` (about 1,000 lines).

The general map loader still parses global map metadata, human and train lists, and map tiles. Chrono
configuration and application now live in `src/map/chrono/MapChronoConfigLoader.cpp`; ticket-pack and
currency definitions live in `src/map/tickets/MapTicketCurrencyLoader.cpp`.
Environment parsing lives in `src/map/environment/MapEnvironmentConfig.cpp`; ground texture tiling and
sidecar discovery live in `src/map/ground/MapGroundTextureConfig.cpp`; traffic density interpolation
and population scaling live in `src/map/traffic/config/MapTrafficDensity.cpp`. The remaining parsers
share text and diagnostic helpers and still warrant further boundary work.

**Recommendation:** Move cohesive configuration readers behind domain-owned source files and a
small shared parsing interface. Keep the shared text decoding and primitive parsing helpers in an
internal module, and preserve diagnostics and section ordering during extraction.

### R8. Medium: Collision preparation still spans scenery, road, and spline responsibilities

**Locations:** `src/map/collision/MapCollisionBuilder.cpp` (about 600 lines) and
`src/map/collision/scenery/MapSceneryCollisionIndex.cpp` (about 1,440 lines).

Scenery asset parsing, placement projection, collision indexing, and clipping now live in
`map/collision/scenery/MapSceneryCollisionIndex.cpp`. Road-profile and spline-strip tile mesh
construction remains in `MapCollisionBuilder.cpp`, with pole collision fitting in
`map/collision/poles/MapPoleCollisionBuilder.cpp` and road connection metadata loading in
`map/collision/road/MapRoadConnectionIndex.cpp`. The road builder consumes the scenery index through
a private tile-assembly interface.

**Recommendation:** Continue narrowing the tile-assembly interface and move remaining surface-map
resolution helpers into the road collision domain. Keep the vertex budget and surface material
propagation owned by road mesh construction.

### Cross-cutting improvement: Make ownership and cache lifetime contracts discoverable

Several modules combine worker futures, shared cached assets, renderer-owned GPU resources, and
simulation-thread state. Continue adding short ownership/thread-affinity notes at component
boundaries and name cache lifetime/invalidation policy in the owning type. This complements the
existing cache and streaming recommendations above and helps prevent future refactors from
moving publication or destruction onto the wrong thread.

This follow-up moved map environment, ground, traffic-density, Chrono, ticket, and currency code; split tile and
Chrono validation; and moved script scheduling and passenger runtime into app domains. Pole collision,
road connection loading, and scenery collision indexing now have their own map collision sources. No
tests or builds were run.
