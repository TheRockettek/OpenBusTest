# Diligent Renderer Migration TODO

The Diligent work below is split between reusable components/probes and production integration.
The production application now uses Diligent Vulkan exclusively for frame presentation and always
creates a GLFW no-API window; `OPENBUS_RENDERER` no longer selects a renderer. The production
executable does not link or import the OpenGL system library, and CMake no longer requires the
OpenGL package. Legacy-only OpenGL probe registrations and the OpenGL lighting benchmark have been
retired, and the legacy map draw translation unit plus unused vehicle draw/texture translation
units are no longer in the source tree. Full OpenGL removal is now complete: no OpenGL renderer
sources, API headers/calls, GL-only tests, OpenGL package/link requirement, or optional GL runtime
mode remain. The map renderer retains CPU streaming, traffic, script, terrain-query, and
Diligent-facing source data without graphics API state. Equivalent Diligent map-capture coverage
and representative in-game visual/performance validation remain outstanding.

## Migrated foundations

- [x] Remove the obsolete bgfx OpenGL lighting preview and OpenGL ImGui backend;
  production UI uses Diligent and backend-neutral widget probes link the shared ImGui core.
- [x] Remove the OpenGL frame presenter and backend-type dispatch; presentation now uses only
  the Diligent implementation through the shared lifecycle interface.
- [x] Remove the CMake OpenGL package requirement and system-library link; remaining legacy GL
  calls are currently routed through GLFW-loaded function pointers.
- [x] Diligent 2.5.6 Vulkan production backend, frame host, presenter, resize/suspend handling, and probes.
- [x] Drain and destroy the active frame presenter before destroying the GLFW window, and log
  explicitly if the idle wait fails.
- [x] Make Diligent the sole production renderer: create a GLFW no-API window, initialize the
  Vulkan presenter unconditionally, and remove runtime backend selection and the OpenGL startup
  fallback.
- [x] Expose `DiligentFrameRenderer` through the shared `RendererFramePresenter` lifecycle so the
  app can use the same resize, suspension, VSync, idle, and present interface.
- [x] Add a validated Win32 no-API window/swap-chain bridge and frame-renderer factory that uses
  framebuffer dimensions and persisted graphics preferences; production startup uses this factory.
- [x] Separate `MapRenderer` CPU map/scenery state from renderer resources; remove its legacy
  OpenGL texture, geometry-upload, cleanup, and draw paths while preserving streaming and
  Diligent-facing source data.
- [x] Preserve initial CPU map streaming and road-index availability in the Diligent probe without
  creating an OpenGL context or retaining disabled GL resource state.
- [x] Log road texture surface-CFG diagnostics during Diligent tile preparation, matching the
  existing OpenGL map-loader warning behavior instead of silently dropping invalid weather metadata.
- [x] Move pure camera matrices and pose helpers into a backend-neutral `openbus_camera` module,
  separate from the renderer library. Expose perspective-matrix construction while
  preserving the legacy near/far depth convention and validating invalid dimensions. The
  Diligent scene dispatcher now consumes backend-neutral matrices; production startup is Diligent-only.
- [x] Build a Diligent camera view directly from camera position/direction/up plus viewport/FOV,
  without reading OpenGL matrix state; the Diligent scene dispatcher uses the selected production
  camera view and projection.
- [x] Extract production free, orbit, vehicle-mirror, and interior camera selection into a
  matrix-only `RenderLoop::buildCameraViewMatrix` path used by the Diligent production scene.
- [x] Give the Diligent frame host a device-owned opaque white fallback texture for map, vehicle,
  scenery, and human adapters that need a valid texture view when an asset has no texture.
- [x] Map persisted graphics preferences to Diligent MSAA, FXAA/SMAA composition, anisotropy,
  mip generation, and VSync options with validation in the focused Diligent probe. The frame host
  can consume the options for MSAA, color composition, mip generation, VSync, and the default
  anisotropic sampler level; production setup consumes these preferences and reports the active
  device's anisotropy support and applied level in the graphics settings UI.
- [x] Require the Diligent renderer for the production `OpenBus` target and link its app/frame-host
  libraries; an OpenGL-only production build is no longer supported.
- [x] Diligent textured meshes, material/texture support, and reusable asset components for maps,
  vehicles, scenery, and pedestrians.
- [x] Backend-neutral motion history and Diligent motion render targets.
- [x] CPU-side reusable geometry preparation for map surfaces, road strips, scenery, vehicles, and
  pedestrian meshes.
- [x] Diligent map tile assets and a bounded asynchronous terrain/water preparation path.
- [x] File-backed Diligent map tiles can prepare spline-profile road batches when supplied a
  finalized map-wide `MapRoadConnectionIndex`; road GPU resources are published on the render thread.
- [x] `MapRenderer::roadConnectionIndex()` exposes the production map loader's finalized index as a
  shared read-only handle after asynchronous map indexing completes.
- [x] `MapRenderer` exposes its immutable map definition, asset root, and base ground-texture index
  for a Diligent tile-window caller.
- [x] `DiligentFrameRenderer` owns its Diligent map tile set, accepts file-backed window requests,
  publishes completed tiles before scene submission, and exposes tile draw data only during a frame.
- [x] Diligent scenery preparation/seasonal texture cache, runtime/script textures, and an experimental
  ImGui path with UI-frame cleanup when scene submission is aborted.
- [x] Caller-driven scenery-cache retention/eviction; stale queued work is dropped and stale running
  preparations are discarded before GPU upload.
- [x] The Diligent frame host exposes guarded map-tile request, publication, eviction, and
  read-only in-frame access APIs.
- [x] Failed Diligent scene composition can abort cleanly, reset the host lifecycle, and invalidate
  temporal history before the next submission; callers can explicitly abort a scene after a draw or
  composition exception, and both object-pose and motion history are invalidated transactionally.
- [x] Add a frame-host `renderFrame` transaction that wraps camera/environment setup, scene callback,
  composition, and presentation, aborting and propagating any caller-side scene failure.
- [x] The frame host can own the `MotionHistory` submit boundary, committing only after successful
  presentation and invalidating history on suspension or submission failure.
- [x] Add an active-scene frame-host API for drawing a prepared `DiligentVehicleAsset`; production
  vehicle batching/materials still need to populate and call it.
- [x] Add active-scene frame-host APIs for drawing all prepared human submeshes or explicitly
  selecting opaque and transparent material passes; preserve back-to-front blended ordering and
  validate pass selection in the Diligent renderer probe. Production map pedestrians, alighted
  passengers, and waiting queue actors now use these passes.
- [x] Add a managed human-asset draw path that resolves view-specific pose history and object
  transform motion history from frames actually submitted by the host.
- [x] Add frame-host ownership, source-generation replacement, and caller-driven retention/eviction
  for prepared human assets; the active main view retains scheduled passenger and map-traffic
  sources across frames.
- [x] Expose CPU-prepared human model geometry, decoded textures, skin weights, and material state
  from `MapRenderer`, with per-batch material remapping and a path that does not issue OpenGL
  buffer uploads.
- [x] Add an app bridge that prepares retained human sources as frame-host-owned Diligent assets;
  main-view map-traffic, alighted-passenger, and waiting-passenger call sites use the bridge.
- [x] Support both scene-attached and UI-only Diligent ImGui frames; route the existing
  `RenderLoop` startup/status, pause, and gameplay UI through backend-aware begin/present helpers.
- [x] Add an actor submission adapter that reproduces map-traffic heading/seat transforms, builds
  current gait and seated bone palettes, and forwards visibility, culling, and motion-history keys
  to the frame host; production main-view calls cover map traffic and standing passenger placements.
- [x] Add an auxiliary-view pedestrian submission path that composes caller-provided view and
  projection matrices, performs view-specific sphere culling, and draws current skinning without
  reading or modifying main-view pose/motion history; the traffic-actor adapter reuses production
  heading and seated/gait pose construction. Production reflection targets now use this path.
- [x] Add human placement submission with active-frame transforms, conservative frustum culling,
  explicit visibility gating, and pose/motion validity results; hidden or culled poses do not enter
  temporal history.
- [x] Add guarded frame-host submission for prepared Diligent scenery batches and trees, including
  opaque, transparent, and transmap-depth-prepass paths; live map-placement extraction, pass
  ordering, and runtime texture updates remain pending.
- [x] Add asset-level scenery submission that filters batches by pass, sorts transparent batches
  and no-Z-write trees together by view depth, submits opaque trees in the opaque pass, and derives
  placement motion from rendered transform history; synthetic coverage verifies ordering, pass
  routing, and first/next-frame validity.
- [x] Add placement-level submission that derives model-view and clip transforms from the active
  frame matrices, performs conservative placement-sphere frustum culling, and keys motion history
  by stable placement and view IDs; runtime texture/material-state resolution remains pending.
- [x] Expose an active-scene spotlight upload API and a reusable world-to-view conversion helper
  with nearest-light selection, cone validation, and float-range checks.
- [x] Expose a frame-host adapter that accepts the production-selected view-space vehicle
  spotlights; the live loop still needs to call it during Diligent scene submission.
- [x] Add a reusable Diligent directional-light policy bridge matching production weather
  brightness and reflection ambient-floor behavior; live scene setup and weather/fog rendering
  remain pending.
- [x] Add per-view Diligent exponential weather fog with production visibility, fog-layer,
  camera-height, weather-color, and view-up behavior; live weather-state submission remains pending.
- [x] Bundle per-view Diligent lighting, fog, and background color and allow the frame host to
  begin with the shared environment; production weather-state submission remains pending.
- [x] Bridge the production `SystemVariables` weather/sun state and validated camera into one
  Diligent scene environment, and allow temporal frame startup from that environment for both
  primary and reflection views. Retain the environment for the active frame so scene adapters can
  use the same per-view lighting and fog values; production loop wiring remains pending.
- [x] Apply a cached negative depth bias to Diligent cutout material pipelines to match the
  production opaque-cutout polygon offset behavior.
- [x] Preserve production vehicle depth writes for cutout and near-opaque batches while keeping
  blended or faded batches out of the depth buffer.
- [x] Preserve source alpha modes when no-Z-write vehicle, human, and scenery materials require
  blending; route those draws through transparent passes without changing cutout discard behavior
  or legacy shadow-caster alpha policy.

## Remaining validation

### Cutover blockers (ordered)

1. Validate production window/presenter operation on supported Vulkan devices. Startup now creates
   a `GLFW_NO_API` window and has no OpenGL initialization or runtime fallback.
2. The production `draw()` dispatch now submits only through the Diligent frame transaction, which
   submits map tiles, main-view scenery, vehicles, pedestrians, weather, passengers, and UI.
   The former OpenGL scene implementation, OpenGL ImGui backend, and legacy renderer source files
   have been removed from the build.
3. Validate live map, vehicle, human, lighting/shadow/reflection, weather, and post-processing
   behavior with representative assets and supported Vulkan devices.
4. Validate ImGui/UI, settings, input capture, screenshots, and debugging against representative
   gameplay and assets.

The production application now initializes Diligent unconditionally and cannot select or construct
an OpenGL presenter. OpenGL implementation sources, probes, and link dependencies have been
removed. Representative live-game parity and supported-device validation remain outstanding.

The Windows Clang/MSVC build uses DiligentCore's static Vulkan backend. CMake excludes its unused
Vulkan shared-DLL target from the default build because that upstream target supplies GNU
whole-archive flags that are incompatible with `lld-link`.

These are production-integration tasks, not requests to recreate the already-probed standalone
components. File paths identify the current integration surface; implementation may also require
neighboring files.

### 1. Production backend and frame lifecycle

- [x] Create the production game window without an OpenGL context and initialize the
  `DiligentFrameRenderer` against its native window unconditionally
  (`src/app/runtime/RenderLoop.h`, `src/app/runtime/RenderLoop.cpp`).
- [x] Route drawable resize, zero-size suspension/restoration, VSync, idle waits, and shutdown
  through the shared presenter and Diligent host; invalidate motion history after discontinuities.
- [x] Route production scene submission exclusively through the transactional Diligent frame,
  preserving frame timing, simulation updates, menu/game state transitions, and error reporting.
  Remove the old OpenGL draw implementation and OpenGL ImGui backend from the production target;
  shared renderer/build dependencies remain to be separated.
- [~] Keep startup/menu controls working with the Diligent ImGui path. The current startup UI and
  normal UI use the Diligent frame host when one is supplied, including UI-only menu frames. A
  game-independent input-policy probe covers keyboard/text/mouse capture, pause/debug-menu keyboard
  availability, and world-gizmo capture; live controls and input/settings parity remain unvalidated.

**Done when:** the normal game can start, resize/suspend, render a frame, and shut down using only
the Diligent backend, with no OpenGL context required.

### 2. Map tiles, roads, scenery, and chrono

- [x] Connect the production map-stream entry point to Diligent tile-window requests, publication,
  and eviction for the active Diligent production renderer.
- [x] The frame host's map-source overload obtains `roadConnectionIndex()` and skips scheduling
  until the shared index is finalized; it also forwards the map definition, asset root, and base
  ground-texture index.
- [x] Add a pre-frame map-resource update that refreshes the Diligent tile window and retained
  scenery assets/placements together, with the whole update deferred until road indexing is
  complete.
- [x] Add a coordinated map-frame adapter that advances the production map stream before syncing
  Diligent tiles and scenery at the same world position. Production now updates tiles with map
  streaming and refreshes the scenery snapshot/resources before Diligent scene submission.
- [x] Connect the shared production map-stream entry point to Diligent tile resource synchronization;
  refresh retained scenery assets and placement snapshots before each Diligent scene frame.
- [x] Add active-scene frame-host forwarding for Diligent terrain, water, and road draw passes.
- [x] Exercise the production map bridge with a finalized road index and file-backed road tile;
  verify an unfinished index defers scheduling, the tile publishes road geometry, index changes
  trigger re-preparation, cutout alpha metadata and pass submission are retained, and the tile is
  evicted after leaving the streamed window.
- [x] Derive tile-specific previous clip transforms for terrain, water, and roads when the frame
  host manages `MotionHistory`, so static tiles retain correct camera and tile-origin motion.
- [x] Add a secondary-view map-tile pass adapter for terrain, opaque/cutout/transparent roads, and
  water using caller-supplied camera matrices without mutating main-view motion history; reflection
  probe coverage verifies terrain submission and phase routing. Production reflection-camera and
  texture wiring remains pending.
- [x] Add secondary-view scenery placement orchestration with view-specific frustum culling,
  transparent placement ordering and shared batch/tree depth ordering, asset/runtime-texture pending
  states, seasonal resolution, and script/text texture validation. Opaque, transparent, and
  transmap-prepass draws use caller-supplied matrices without main-view motion history; the
  reflection probe covers draws, pending resources, and culling. Production reflection
  placement/material wiring remains pending.
- [x] Call the coordinated map-frame overload from the production loop when a Diligent presenter is
  active, so streaming and resource synchronization use the same position.
- [x] Audit Chrono changes that can alter spline placements or links: startup applies the selected
  tile overrides to `MapDefinition` before `MapCollisionStreamer` is constructed, and its lazily
  built road index reads that finalized definition. No runtime date-reselection API exists, so the
  current lifecycle does not need an index rebuild; if runtime reselection is added, recreate the
  streamer/index and invalidate the affected tile cache (whose signature includes overlay paths
  and the road-index signature).
- [ ] Connect prepared road-bearing Diligent tiles to the production tile lifecycle. Diligent CPU
  tile-preparation failures are surfaced and retried with bounded exponential backoff; preserve the
  remaining map-loader behavior, road bounds, motion validity, and opaque/cutout/transparent pass
  ordering in production. The hidden-window probe now constructs the real `MapRenderer` without a
  GL context, verifies linked splines across adjacent tile boundaries, streams both road-bearing
  tiles through the production bridge, preserves cutout and moisture CFG metadata, and submits
  terrain, water, and roads. Representative-map visual parity and broader weather metadata behavior
  remain to validate.
- [x] Add frame-host water/road submission and sort transparent batches by projected active-view
  depth; production pass ordering, frustum culling, and live calls remain pending.
- [x] Connect main-view Diligent map-scenery placement submission with frustum culling, opaque,
  transmap-depth-prepass, and transparent phases; synchronize seasonal, scripted, and text textures
  and retain assets for the active tile set.
- [x] Replace legacy OpenGL map-object submission with the Diligent placement path while preserving
  production LOD/fade behavior, attachment edge cases, and visual parity. Main, reflection, and
  scenery-shadow submissions now select a single LOD with the production distance thresholds and
  apply the shared projected-size fade using each view's configured threshold; partially faded
  opaque/cutout batches and trees are routed through the sorted blended phase. Representative asset
  and attachment parity remain to validate.
- [x] Expose active tile-selected map lights and add a backend-neutral Diligent conversion helper
  for nearest-light selection and world-to-view conversion. This remains a reusable bridge; the
  production `RenderLoop` still needs to supply the active view and call the Diligent light API.
- [x] Add an active-scene frame-host API that transforms and uploads selected map lights to the
  Diligent point-light buffer; reject updates outside scene submission. Point and spot-light
  counts are cleared at the next frame boundary to prevent stale scene lights.
- [x] Add an app-side `MapRenderer` bridge for Diligent tile scheduling/publication/eviction and
  view-specific active-light upload; the Diligent scene branch now calls the main-view light API.
- [x] Add a main-view tile-pass orchestrator that uses active frame matrices and frame-host motion
  history for terrain, opaque/cutout roads, water, and transparent roads.
- [x] Split main-view map tiles into opaque and transparent phases so Diligent scenery can be
  submitted between them; preserve the existing combined helper behavior for callers using `All`.
- [x] Wire the Diligent scene branch to submit main-view map tiles and upload active map lights
  inside its frame transaction; production startup still does not construct the Diligent presenter.
- [x] Share the production weather-brightness-to-map-light-strength policy with Diligent and add
  environment-aware primary- and secondary-view upload helpers; the Diligent scene branch invokes
  the primary-view helper.
- [x] Add a secondary-view map-light upload adapter that configures the supplied Diligent mesh
  renderer directly, leaving main-view light state unchanged; reflection probe coverage includes a
  selected point light.
- [x] Expose `MapRenderer`'s active tile radius and add a Diligent map-bridge overload that reuses
  the production streaming radius rather than requiring a duplicated caller constant.
- [x] Expose the deduplicated scenery config and seasonal-texture sources for the production active
  tile set, with a Diligent bridge to retain, request, and publish those resources.
- [x] Expose active scenery placement snapshots with current transforms, bounds, source tiles, and
  stable per-placement motion IDs shared across material batches; production culling, visibility,
  runtime materials, and actual draw submission remain pending.
- [x] Carry the active placement's non-owning scenery-variable state through the Diligent bridge
  for material selection and visibility evaluation while its owning `MapRenderer` remains alive.
- [x] Include the active placement snapshots in the Diligent map-scenery update result so a
  production caller receives streaming resources and corresponding transforms together.
- [x] Carry each placement's asset root into the scene snapshot and add cache-backed placement
  submission that explicitly reports assets not yet published; add a pass-level placement
  orchestrator with aligned per-placement runtime texture state and frustum culling before
  runtime-texture synchronization; the production loop still needs to invoke it.
- [x] Add stable back-to-front ordering for transparent map placements using the active view depth;
  the placement orchestrator consumes this ordering; the live loop still needs to invoke the passes.
- [x] Forward each map placement's live variable state through placement submission so scripted
  visibility gates are evaluated per instance; fully hidden batches do not enter motion history.
- [x] Add a map-placement submission adapter that builds per-batch seasonal/dynamic/text draw state
  from placement variables and validates resource-array alignment; it synchronizes script/text slots
  by placement ID and retains them with the active streamed placement set. The production loop still
  needs to call the adapter in the scene passes.
- [x] Reject scenery submissions that omit required script/free-map or text texture views, avoiding
  silent rendering with an unrelated base-texture fallback; missing runtime slots are reported as
  pending rather than drawn.
- [x] Expose the production-selected tree season from `MapRenderer` and carry it with Diligent map
  placements; the scenery submission adapter resolves cached seasonal textures and falls back from
  snow to winter consistently with the OpenGL path.
- [x] Call the map-light frame-host API from the production loop. Preserve per-view light updates
  when streamed objects or chrono states change.
- [x] Carry the startup-selected Chrono tile set through `MapRenderer` into Diligent streaming,
  including merged object/spline overrides; cache signatures include active overlay paths and the
  road-index signature so changed Chrono sources reprepare. Runtime date reselection is not exposed
  by the current UI.

**Done when:** a representative streamed map renders terrain, water, roads, scenery, and lights
through Diligent while moving across tile boundaries and changing chrono selections.

### 3. Vehicles and runtime materials

- [x] Add a reusable Diligent animation-group hierarchy composer with stable per-vehicle/group
  motion keys, parent-cycle validation, and per-group geometry-history validity.
- [x] Add an opt-in app adapter that reuses production `Vehicle` animation evaluation and emits
  Diligent group transforms keyed by the vehicle ID and display-part index.
- [x] Adapt retained production vehicle batch geometry and static material/depth state into
  `DiligentVehicleBatchSource`; snapshot decoded base, material-array, and static auxiliary texture
  data from production requests without blocking or publishing partially decoded batches.
- [x] Add a production vehicle preparation entry point that applies current material selections
  without issuing OpenGL buffer uploads and starts asynchronous base, material, and auxiliary
  texture requests before building Diligent batch sources. Script/text texture refresh and live
  asset/draw ownership remain pending.
- [x] Add focused probe coverage for vehicle batch geometry/material mapping and explicit rejection
  of unsupported alpha modes or missing required texture sources.
- [x] Cover asynchronous production texture snapshots, including incomplete-request deferral,
  cached base/auxiliary textures, and material image-array layers.
- [x] Aggregate production batch sources and runtime overrides across all display parts while
  preserving display-part and per-part batch identity.
- [x] Convert current batch alpha, depth, lighting, UV-offset, and visibility state into
  transaction-independent per-frame Diligent material overrides.
- [x] Preserve typed U/V texture address modes from mesh loading through runtime material selection,
  opaque-batch merging, and Diligent sampler overrides; probe clamp and mirror selection.
- [x] Carry production alpha-only vehicle texture state through Diligent material overrides and
  preserve OpenGL's white-RGB/texture-alpha sampling behavior in the shared shader; cover conversion
  and rendered pixels.
- [x] Bind immutable samplers in 2D and array spotlight shadow pipelines by their explicit HLSL
  sampler-variable names; the Vulkan probe verifies those pipelines initialize without unassigned
  sampler errors.
- [x] Add per-vehicle, revision-aware Diligent storage for production script/text texture slots and
  batch-addressed free/text-map overrides.
- [x] Let `DiligentFrameRenderer` own reusable vehicle assets per Diligent device, keyed by the
  stable vehicle ID and source generation; expose pre-frame preparation and live-set eviction.
- [x] Add a pre-frame live-vehicle orchestrator that starts/finishes available asset preparation,
  reports incomplete asynchronous texture requests as pending, and evicts assets outside the
  current vehicle set.
- [x] Synchronize per-vehicle script/text textures during an active Diligent frame, rebuild current
  material-state overrides, and reset runtime texture storage when the vehicle script runtime is
  replaced.
- [x] Add a production vehicle orchestration adapter for pre-frame asset preparation and in-frame
  drawing with current animation-group transforms, variable/viewpoint visibility, material state,
  and script/text texture overrides.
- [x] Preserve independent nearest/linear sampling for Diligent free and text maps, with GPU
  coverage for both sampler paths.
- [x] Add a frame-host vehicle-group transform path that records current animated transforms in
  transaction-managed history and derives previous clip transforms. The production adapter also
  gates groups by variable, viewpoint, active LOD, and view-frustum visibility without recording
  unseen groups; the live loop still needs to call the adapter and submit the resulting groups.
- [x] Add a secondary-view vehicle adapter for reflection-style passes; it uses the supplied
  view/projection for animated groups, viewpoint/LOD/frustum filtering, and current material
  overrides without modifying main-view motion history. Production camera/texture wiring remains
  pending.
- [x] Add explicit Diligent vehicle opaque and transparent draw passes while retaining the existing
  all-batches path; this lets a production scene order vehicle transparency across the rest of the
  frame. The live-vehicle bridge accepts precomputed group transforms and material overrides so
  motion history is recorded once and reused across the passes. Add a scene-pass orchestrator that
  keeps opaque input order and sorts transparent vehicle instances back-to-front, while each asset
  sorts its blended batches. The live loop still needs to submit these passes.
- [x] Make Diligent vehicle scene preparation advance production animation state once before
  checking asset readiness, so async-pending vehicles continue to animate; callers reuse the
  prepared state across opaque, transparent, shadow, and secondary-view submissions rather than
  advancing animation per pass.
- [x] Add a view-space adapter for the production vehicle spotlight payload to Diligent spot lights.
- [x] Prepare Diligent vehicle geometry without OpenGL buffer creation, advance production
  `ensureLoaded` work for the active view, and publish/retain assets before scene submission.
  Vehicle preload now queues CPU texture requests for Diligent instead of attempting legacy OpenGL
  texture uploads.
- [x] Wire the production Diligent main-view scene to the prepared assets and frame-host vehicle
  passes. Build transforms matching player, ODE, and placed-traffic roots; reuse production
  animation groups, material overrides, LOD/viewpoint/visibility culling, and transparent sorting.
  Vehicle rendering now uses only the Diligent backend.
- [x] Connect runtime animation/material-group selection and script/text texture overrides to
  Diligent scene preparation, reusing each prepared state across opaque and transparent passes.
- [x] Invalidate Diligent temporal history after the explicit player map-bus
  teleport transaction, preventing pre-teleport transforms and animation state from being reused.
- [x] Detect other per-vehicle translation discontinuities by stable vehicle/subobject key using a
  frame-time-scaled displacement bound; newly visible objects already start invalid.

**Done when:** moving and animated vehicles match the OpenGL baseline for visible materials and
produce valid motion data without reading GPU state back to the CPU.

### 4. Pedestrians and passengers

- [x] Add frame-transactional human-pose history keyed by object and view; commit only after
  successful presentation and invalidate on resize, suspension, or failed composition.
- [x] Add scene-wide human material-pass adapters that preserve opaque actor order, sort transparent
  actors back-to-front, and validate actor IDs, assets, poses, and transforms. The placement path
  routes every pass through frame-host frustum checks and rendered-frame pose/motion history.
- [x] Prepare traffic placements from production heading, gait, and standing/seated inputs into
  owned pass-ready pose and transform state; unpublished model generations are reported as pending.
- [x] Prepare and retain Diligent human assets once before scene submission for the scheduled
  passenger and map-traffic model sets; retain CPU sources across frames to avoid recopying geometry.
- [x] Submit map-traffic pedestrians and nearby alighted passengers through the Diligent placement
  and skinned-mesh passes, using stable motion IDs, production gait/route poses, culling, and
  frame-transactional current/previous pose history.
- [x] Submit nearby waiting-queue passengers using held/authored queue poses and shared stable
  stop/arrival motion keys; update rendered-queue snapshots only after successful presentation.
- [x] Reuse production queue-approach and return-to-spawn interpolation, walking gait, and
  route/call matching for waiting passengers in the Diligent main view.
- [x] Submit passengers remaining seated on player and active AI buses with production articulated
  cabin-section/seat transforms, stable vehicle/seat keys, and current seated bone palettes.
- [x] Submit boarding and alighting passengers through Diligent using production cabin paths,
  service progress, shared vehicle/seat motion keys, and seated/standing pose transitions.
- [x] Port waiting passenger ticket-machine/payment/stamper actor poses into the Diligent main
  view; animated coin-change visuals now render in Diligent as a batched primitive pass with
  valid depth and explicitly invalid motion metadata. Ticket and cash prop models remain to migrate.
- [x] Define backend-neutral stable motion keys for waiting passengers (stop/arrival) and seated
  passengers (vehicle/seat), and reuse them in the existing renderer.
- [x] Include the motion subobject in Diligent human pose-history keys so passengers sharing a stop
  retain independent previous bone palettes for each view.
- [x] Validate that human pose-history and motion-history keys refer to the same object and
  subobject before scene submission.
- [x] Expose per-actor draw, culling, pose-history, and motion-history validity from managed
  Diligent human scene passes.
- [x] Invalidate pose and motion history when a passenger changes between standing and seated
  geometry, then restore validity after a stable rendered frame.
- [x] Invalidate previous bone palettes when a prepared human asset generation changes, then
  restore history after a stable frame using the replacement asset.
- [ ] Preserve ticket-transaction animations in Diligent scene passes; actor poses are routed
  through the main human pass, printed tickets render as attached primitive cards, and cash-change
  coins render as batched primitives. Ticket cards and cached queue poses now require a prepared
  passenger actor, avoiding orphan props when the actor asset is unavailable or outside render
  range. Shared human-model normalization now measures bounds from triangle-referenced positions,
  so unused OBJ outliers cannot alter scale. Synthetic scale and renderer probes pass, but
  representative OMSI human asset packs are unavailable here; production scale and live visual
  parity still need validation.

**Done when:** standing, walking, waiting, boarding/alighting, and seated pedestrians render with
the correct materials and skinning, including valid/invalid motion behavior at lifecycle boundaries.

### 5. Lighting, shadows, reflections, and weather

- [ ] Port production ambient/directional/point/spot light selection and material parameters to
  Diligent. Map lights, production-selected vehicle spotlights, and the configured solar direction
  now reach the main view; Diligent reflections now use the same validated
  `OPENBUS_REFLECTION_AMBIENT_FLOOR` setting as OpenGL. Remaining ambient/material policy and
  representative visual parity still need validation.
- [x] Preserve per-batch vehicle interior lights in Diligent materials, using vehicle-root view-space
  positions and the production light color, controller, attenuation, and intensity policy.
- [x] Apply Diligent point and spot illumination after night-map and interior-light contributions,
  matching the production material shader's temporal lighting order.
- [x] Match production directional specular behavior by using geometric normals and explicit
  weather-brightness scaling in Diligent materials.
- [x] Forward production road-water, classified-road snow, and ground-snow state to main and
  reflection map passes; match road albedo/specular and terrain/road snow coverage policies.
- [ ] Integrate production spotlight scheduling and generated shadow-map layers; support transparent
  and vehicle-animation caster filtering. The live Diligent path now uses a bounded four-layer
  cache, the existing adaptive update budget, AI refresh policy, player/AI reservation, and
  least-recently-updated ordering, and gathers opaque vehicle and skinned-human casters plus
  opaque/cutout terrain, roads, and map scenery (including seasonal
  cutout textures). Map scenery now honors no-Z-write/no-Z-check filtering, includes near-opaque
  alpha cutouts, and uses transmap cutouts for eligible transparent/faded batches. Vehicle alpha
  modes 1 and 3 apply production cutout thresholds after runtime material alpha and visibility fade,
  while alpha mode 2 keeps its legacy solid-shadow behavior. Shadow-camera history is committed
  only after its layer draw completes, so an incomplete pass is not advertised as fresh. Other
  transparency cases and visual parity remain.
- [x] Add a Diligent sampled depth-array resource with separately clearable per-light slices, avoiding
  whole-atlas depth clears; scheduling integration and lighting sampling remain pending.
- [x] Let the Diligent frame host optionally own and configure the depth-array resource outside
  scene submission; active-frame reconfiguration is rejected.
- [x] Add a frame-host pass that clears a selected layer, draws caller-filtered opaque static or
  currently skinned human meshes into it, and restores scene targets and viewport.
- [x] Sample 2D and selected 2D-array layers for cutout shadow casters, including per-vertex
  material-array layers used by vehicle batches.
- [x] Support current-pose skinning in the Diligent shadow pass and require an explicit palette for
  skinned caster submissions.
- [x] Build animated human shadow casters from the asset's seated/standing submeshes and current
  pose; blended human materials are excluded from the opaque depth pass.
- [x] Build vehicle shadow casters from visible animation groups and current material overrides;
  blended batches are excluded, and texture-array cutouts retain per-vertex layer selection.
- [x] Add a vehicle frame-host bridge for submitting asset-derived shadow casters to a selected
  spotlight layer, plus a production-vehicle adapter that resolves current runtime overrides and
  visible animation groups using the light clip-from-view transform. Live scheduler/call-site wiring
  remains pending.
- [x] Add a scene-wide vehicle shadow pass that gathers opaque casters from all prepared vehicle
  states before submitting the layer, ensuring the shared depth slice is cleared only once per light.
- [x] Add the equivalent scene-wide pedestrian shadow pass, gathering current standing/seated poses
  before clearing and drawing each scheduled shadow layer.
- [x] Add per-spotlight clip-from-view transforms and 3x3 PCF depth-array sampling to Diligent
  spot-light illumination; production scheduling and transform submission remain pending.
- [x] Bridge the existing world-space spotlight shadow camera into Diligent clip-from-view space,
  including the active camera inverse and Diligent NDC-depth conversion.
- [x] Add an adapter that applies scheduler-selected shadow cameras, layer indices, and bias to
  already selected Diligent spotlights, disabling shadows when camera history is unavailable.
- [x] Add a frame-host vehicle-spotlight upload that applies aligned scheduler shadow bindings to
  the production-selected view-space lights; the live loop still needs to submit its selected
  candidates and generated shadow layers.
- [x] Add a single-sample, resizable Diligent offscreen reflection color/depth target with
  shader-resource views; pass-specific camera setup and production-loop wiring remain pending.
- [x] Let the active Diligent frame host configure indexed reflection targets and execute a
  color-only mesh pass that clears its target, isolates view lighting, restores scene attachments
  and viewport on success or draw failure, exposes the sampled color texture, and supports
  visibility, frame-interval, and maximum-frame-rate throttling. The production loop now sizes and
  schedules targets from authored mirror cameras and persisted preferences, then renders visible
  map tiles, scenery, vehicles, and pedestrians using each mirror camera without advancing
  main-view motion history. Reflection-target visibility is derived from explicit main-camera
  matrices without invalidating prepared vehicle materials. Sampled textures are bound to matching
  single-base-texture, single-layer, and up-to-eight-layer material-array slots with the legacy
  vertical UV flip.
- [x] Preserve the production reflection camera's view, projection, combined view-projection,
  position, and render dimensions in a backend-neutral snapshot for Diligent secondary-view
  consumers; the live Diligent reflection pass now builds its camera directly from authored
  camera state.
- [x] Convert captured OpenGL reflection projections to Diligent's clip-depth range while retaining
  the Vulkan backend's viewport Y handling; provide the same conversion for main-view matrices,
  validate near/far depth mapping, and reject incomplete camera snapshots. Live Diligent scene
  submission remains pending.
- [x] Let the Diligent frame host begin temporal frames directly from the validated, converted
  camera-view structure so render dimensions and matrices stay paired.
- [x] Render production map tiles, scenery, vehicles, and pedestrians into indexed Diligent
  reflection targets with per-camera matrices, lighting, and restored main-view camera state.
- [x] Bind sampled reflection targets to matching single-base-texture and single-layer vehicle
  batches using the existing reflection texture name/index convention and vertical UV flip.
- [x] Support reflection references mixed into up to eight material texture-array layers; source
  bridge and GPU probes verify selected-layer replacement and preservation of unrelated layers.
- [ ] Validate reflection clipping, transparency ordering, and visual parity against representative
  assets.
- [ ] Reproduce production weather effects, moisture/snow/material updates, fog/sky behavior, and
  light/night-map policy in the Diligent scene. The main view now renders the production procedural
  cloud styles and deterministic rain/snow particles, and reflection targets render clouds using
  their own camera/fog inputs. Representative weather visual parity remains.
- [ ] Implement any remaining production-specific alpha/depth behavior and validate cutout offset
  against representative assets. Main-view cutouts use the production negative polygon offset,
  and Diligent spotlight cutout casters now use a separate positive-bias pipeline; representative
  asset validation remains.

**Done when:** day/night, weather, shadows, and reflection views are visually and functionally
comparable to the OpenGL renderer.

### 6. Temporal buffers and final image processing

- [ ] Wire `MotionHistory` updates to the transforms and animation poses actually rendered this
  frame. Keep separate history per view/pass and invalidate on camera cuts, teleports, visibility
  changes, skipped frames, resize, and return-to-menu simulation resets. The production loop now
  invalidates temporal state before resetting to the startup menu, and the motion probe covers a
  new timestamp epoch after invalidation. Human pose history now ignores material passes that submit
  no matching geometry, so an attempted-but-empty pass cannot become the previous rendered pose.
- [x] Bind and clear scene color, motion, validity, and depth targets in the production frame
  transaction; resolve all multisampled attachments to their single-sample targets before
  composition.
- [x] Apply the production-selected FXAA/SMAA filter during final Diligent composition, including the
  FXAA fallback selected when requested multisampling is unsupported.
- [x] Audit the legacy renderer for tone mapping/exposure: no production tone-mapping transform
  exists to port; Diligent preserves the available FXAA/SMAA composition path. Any future tone
  mapping requires a separate rendering requirement and reference.
- [x] Add GPU-only motion-vector direction, magnitude, and validity visualizations using resolved
  render targets, expose them through the Diligent debug menu, and highlight invalid vectors without
  normal-frame readbacks.
- [x] Capture Diligent screenshots by copying the composed backbuffer to staging only for explicit
  capture requests; route multi-view capture without OpenGL calls.
- [x] Add a GPU-only logarithmic linear-depth view (0-500 view-space units) sourced from the
  resolved R32 depth metadata target; it requires no normal-frame GPU-to-CPU readback.
- [x] Integrate multisampling and fallback selection with graphics settings. Production selects the
  highest supported power-of-two sample count not exceeding the request across all scene attachment
  formats, and falls back to single-sample rendering with FXAA when multisampling is unavailable.
  The focused probe covers 2x reduction and the 1x/FXAA fallback independently of adapter support.

**Done when:** frame metadata and motion vectors correspond to the displayed frame, and final
composition matches the selected production graphics settings.

### 7. UI, settings, and input

- [ ] Complete and validate startup, pause, HUD, custom-weather, and debug UI through Diligent
  ImGui. `RenderLoop` now routes startup/status and gameplay UI frames through the Diligent host,
  including UI-only menu presentation. Shared input routing now suppresses gameplay keyboard and
  mouse controls while ImGui requests capture and releases active vehicle script bindings. Menu and
  popup states now grant ImGui cursor-shape ownership; the hidden-window Vulkan probe covers cursor
  policy flags and scroll-callback chaining, but live cursor behavior, gameplay controls,
  startup/settings parity, and custom-texture/font behavior still need production validation.
- [x] Consume persisted Diligent graphics options in production setup and prepared resources,
  including VSync, startup MSAA selection/fallback, anisotropy, mip generation, and runtime
  FXAA/SMAA/off composition-filter changes. MSAA sample-count changes require a renderer restart.
- [ ] Integrate any additional production post-processing effects.
- [x] Persist Diligent temporal debug-view selection with graphics preferences.
- [x] Verify window/input behavior when the renderer owns no OpenGL context and while rendering is
  suspended at zero drawable size. `OpenBusDiligentFrameRendererProbe` asserts the GLFW window uses
  `GLFW_NO_API`, exercises Diligent frame submission through zero-size suspension and restoration,
  and checks scroll-callback chaining and cursor-policy state. Live device and window-manager
  behavior beyond the hidden-window probe remains part of end-to-end validation.

### 8. Parity and supported-device validation

- [ ] Add end-to-end comparisons for representative maps, weather/time-of-day, animated vehicles,
  pedestrians, transparency, shadows, reflections, and resize/minimize/restore.
- [ ] Validate GPU resource lifetime, streaming failure reporting, frame pacing, memory use, and
  performance on supported Vulkan devices; test the actual production assets, not only synthetic
  probe scenes.
- [x] Make Diligent the sole production renderer. The comparisons and supported-device
  validations above remain incomplete; this cutover does not assert visual or performance parity.
- [x] Remove legacy-only OpenGL rendering probe registrations and the GL lighting benchmark; keep
  backend-neutral probes and the existing Diligent renderer/scenery probes registered. The former
  GL image/rendering suite has not been ported, so its rendering behavior coverage is currently
  absent rather than proven equivalent.
- [x] Remove the OpenGL renderer implementation, API headers/calls, GL-only tests, package/link
  requirements, and optional GL runtime mode. The former GL image/rendering suite has not been
  ported, so equivalent rendering coverage is not claimed.

## Exit condition

The source and build cutover to Diligent is complete. Overall migration validation remains open
until the required scene, UI, and temporal-rendering behavior is verified on representative assets
and supported Vulkan devices.
