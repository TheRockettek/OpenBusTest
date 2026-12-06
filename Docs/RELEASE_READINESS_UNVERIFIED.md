# Release readiness: unverified items

This document records the remaining evidence gaps from the installed-asset
release-readiness pass. It is not a release certification. Do not mark the
overall TODO backlog complete until the blockers below are closed with
repeatable evidence.

## Verified improvements

- The native OSC backend is the default and does not fall back to Lua when
  compilation fails. Lua remains available only when explicitly selected.
- HTTP scenario jobs now fail with the load error when initial spawn-area tile
  preparation throws instead of remaining `running` after the setup menu
  returns. The focused API probe covers failed-job reporting, and a trace-enabled
  Haren retry returned the missing-profile error in the job result.
- BMP decoding now supports 16-bit BI_RGB (5-5-5) and BI_BITFIELDS images with
  validated contiguous, non-overlapping channel masks. Synthetic RGB565 and
  invalid-mask cases pass, and the installed Baumgarten `str_asphdrk.bmp`
  decodes directly. Baumgarten also exposed Windows-1252 strings in installed
  configuration files; the shared config reader now normalizes UTF-8 and
  Windows-1252 text to UTF-8, and scenery material matching uses UTF-8-safe
  basename handling.
- `OpenBusScriptTextureRuntimeProbe` verifies that failed native compilation
  does not execute generated Lua, while explicit Lua selection still works.
- A mesh-level `[matl_item]` without a preceding `[matl]` now creates an
  implicit material at index 0, emits a warning, and applies supported
  modifiers. Native standalone-item semantics remain unverified.
- The native OSC compiler now closes a legacy conditional implicitly when a
  nested `{else}` is followed by an outer `{else}` without an intervening
  `{endif}`. It emits a warning rather than silently accepting the structure.
- Vehicle model roots are found by walking up to the `Model` directory, which
  allows mesh references in deeply nested model configurations such as
  `Model/Configuration Files/B7TL`.
- With the native backend explicitly selected, HTTP scenarios on BRT Berlin
  loaded both `Vehicles/MAN_DL05/MAN_DL05.bus` and the installed Gemini
  `G1_B7_10.6m_ZF_First_Standard_NewDash.bus`. Both reported
  `capture_ready=true`; capture jobs completed and produced the standard view
  set and manifest.
- A further native HTTP run loaded BRT Berlin with
  `Vehicles/MAN_DL05/MAN_DL05.bus` and captured clear, fog, rain, and snow at
  noon and 23:00. All eight jobs succeeded; each produced six PNGs and a
  manifest recording the requested clock/weather state, `capture_ready=true`,
  and an empty `last_error`. The run used default map traffic (nine traffic
  vehicles in the clear-day manifest), and representative day/night images
  were inspected. This is a local rendering/API smoke matrix for one
  map/vehicle pair, not visual OMSI parity or validation of ice accumulation
  or cabin heating.
- A native HTTP run also loaded Grundorf with
  `Vehicles/MAN_DL05/MAN_DL05.bus`. The API reached `ready`,
  `capture_ready=true`, and an empty `last_error`; the capture manifest
  recorded three passenger routes, 81 traffic vehicles, 52 waiting passengers,
  and produced all six standard-view PNGs. Timetable line/course/trip counts
  were zero, so this is a startup/rendering smoke test, not service validation.
- Native HTTP captures also loaded Bad Karlstein with
  `Vehicles/MAN_DL05/MAN_DL05.bus` and `BotW 2.9` with
  `Vehicles/Dennis_Enviro400/E400_NWFB_fictional.bus` plus
  `Vehicles/Dennis_Enviro400/BoTW.hof`. Both scenarios reached `ready`,
  reported `capture_ready=true` and an empty `last_error`, and completed
  standard-view captures. Bad Karlstein reported 20 passenger routes, two
  traffic vehicles, and 208 waiting passengers. BotW reported 20 passenger
  routes, 20 traffic vehicles, and 208 waiting passengers, but zero timetable
  lines/courses/trips despite the selected HOF; timetable compatibility is not
  established. The E400 audit reports the bus as valid but warns about
  unhandled unsuffixed passenger-cabin ticket-point records and unknown
  `[viewpont]` model records. Their semantics remain unresolved in
  [INSTALLED_ASSET_SEMANTICS_UNVERIFIED.md](INSTALLED_ASSET_SEMANTICS_UNVERIFIED.md).
- Bad Kinzau 3 also reached `ready` with MAN DL05 (37 passenger routes, 30
  traffic vehicles, 460 waiting passengers) and completed a standard-view
  capture. Earlier bounded HTTP attempts for Baumgarten and Berlin-Gatow und
  Kladow did not reach `ready`; Baumgarten reached 111 tiles before failing.
  After the BMP and Windows-1252 fixes above, a new native HTTP run loaded
  Baumgarten with `Vehicles/MAN_DL05/MAN_DL05.bus`, reached `ready` with
  `capture_ready=true` and an empty `last_error`, and completed a six-image
  capture plus manifest. The state reported seven passenger routes, 328
  waiting passengers, no traffic vehicles, and no timetable lines/courses/trips
  because no HOF was selected. The log confirmed native OSC for 25 scripts;
  no Lua selection or fallback was observed. This is map/player startup and
  rendering evidence, not timetable or full asset-parity validation. A second
  native HTTP run with the installed Gemini G1
  (`Vehicles/[BP] Gemini/G1_B7_10.6m_ZF_First_Standard_Gasket.bus`) also
  reached `ready` and `capture_ready=true`, reported seven passenger routes,
  21 traffic vehicles, 328 waiting passengers, and an empty `last_error`, and
  completed six views plus a manifest. Its log confirmed native OSC for 32
  scripts, with no Lua selection or fallback observed. This second run also had
  no HOF, so it does not establish timetable compatibility.
  Berlin-Gatow still fails because its map references the absent
  `Texture\\Bahnmap_Stein_Moos.bmp`; it has no ready state or capture and is not
  counted as validated.
- A bounded native HTTP scenario for Vienna_2005_Line_24A failed with
  `requested map has no valid definition or spawn entry points`; it produced
  no ready state or capture. The installed map directory contains `global.cfg`,
  `ailists.cfg`, description files, and `TTData`, but no terrain/tile files or
  other `.map`, `.sco`, or `.sli` map payloads. This appears to be an incomplete
  installed map copy rather than a runtime-ready scenario, and Vienna is not
  counted as validated.
- The Baumgarten validation process emitted no `[ERROR]`-level log entries,
  but its initialization/runtime logs contained 170 unhandled-configuration-tag
  warnings across 24 distinct tags, plus empty-transmap, timetable-origin, and
  missing-texture warnings. Some tags were already cataloged; newly observed
  installed-only tags and their unresolved semantics are listed in
  [UNIMPLEMENTED_CONFIGURATION_KEYWORDS.md](UNIMPLEMENTED_CONFIGURATION_KEYWORDS.md).
  These logs are not evidence that the installed corpus is warning-free.
- A fresh bounded HTTP attempt on Haren with MAN DL05 remained `running` with
  `scenario selection is being applied` for four minutes. The API state stayed
  at `phase=menu` with no selected map or bus and `capture_ready=false`; no
  capture was produced. Logs show that the 76-tile map index phase completed
  and active-tile loading began, but progress stopped after five terrain tiles:
  six parsed items were waiting for assets, with all four asset workers active
  and six tasks queued. No further progress appeared during the final bounded
  wait. The blocker was not isolated in that attempt; later trace evidence below
  identifies a missing add-on profile. This is not evidence that the map
  reached ready, and Haren is not counted as validated.
- A second Haren attempt after the scenery model-config fixes started loading
  the 76-tile scene and parsed its tile index, but the last log entry was
  `Map tile index parsed; connecting road and traffic route networks.` The job
  remained `running`, API state stayed at `phase=menu` with no selected map or
  bus, and neither index-phase completion nor a capture appeared during a
  further four-minute wait. That trace-less run did not establish a
  network-finalization hang; a later trace-enabled retry exposed a hard
  missing-asset failure during initial tile loading.
- A trace-enabled Haren HTTP run logged `Initial map tile loading failed:
  Could not resolve Diligent map spline profile:
  Splines\ADDON_Bad_Huegelsdorf\Randstein_01.sli`. The referenced file and the
  `Splines\ADDON_Bad_Huegelsdorf` and
  `Sceneryobjects\ADDON_Bad_Huegelsdorf` folders are absent from the installed
  root. `OpenBusMapAssetCheck` scanned 76 tiles and reported 165 missing spline
  references (37 unique profiles) and 2,869 missing scenery-object references;
  2,858 object references resolve into the absent add-on pack (755 unique
  objects). Its 3,899 total findings also include unsupported records and the
  report explicitly remains incomplete. The API job now fails promptly with
  the missing profile path, but no ready state or capture is possible until
  the required asset pack is installed. Haren is not counted as validated.
- A further native HTTP scenario loaded BRT Berlin with
  `Vehicles/MB_C2_EN_BVG/MB_C2_E6_Gn_4T_main.bus`. The API reached `ready`,
  reported `capture_ready=true` and an empty `last_error`, and completed a
  capture containing the standard views, driver view 7, and manifest. This
  exercised the installed two-value `[CTC]` model form and articulated startup;
  it covers one map/vehicle pair only.
- An additional HTTP scenario loaded Cotterell with
  `Vehicles/MAN_DL05/MAN_DL05.bus` using `OPENBUS_SCRIPT_BACKEND=native`.
  Runtime logs confirmed the native OSC backend was enabled for 25 scripts;
  the API reported `ready`, `capture_ready=true`, and an empty `last_error`,
  and capture job `job-2` produced the standard views, driver view 7, and
  manifest. The state had 11 passenger routes, 136 traffic vehicles, and 196
  waiting passengers, but zero timetable lines/courses/trips. Logs reported
  zero complete timetable routes and two partial prefix fallbacks, so this is
  not timetable-service validation. Those catalog counts predate explicit
  HOF selection in the HTTP API and do not establish map/HOF incompatibility.
- The HTTP scenario API now accepts an optional root-relative
  `hof_configuration`, reports the selected HOF in state, and refreshes the
  player timetable catalog before publishing API counts. The focused API probe
  covers HOF selection, extension/existence validation, and traversal
  rejection.
- A native HTTP scenario on Berlin-Spandau selected
  `Vehicles/MAN_DL05/Spandau 94.hof` for
  `Vehicles/MAN_DL05/MAN_DL05.bus` at calendar year 1994 (the map's raw
  metadata is `1986`/`1994`). The API reported `ready`, `capture_ready=true`,
  an empty `last_error`, 129 passenger routes, and 4 timetable lines, 6
  courses, and 1,037 trips. Capture job `job-2` completed with the standard
  views, driver view 7, and manifest. Logs confirmed native OSC for 25 scripts
  and 71 HOF routes / 172 stops. Catalog diagnostics matched 36 map routes,
  found 84 with no matching sequence, 1 ambiguous match, and 8 with too few
  stops. Separately, stop-pose registration reported 62 missing stops on 25
  routes, including 14 with no located stops. This validates a selected
  map/HOF pair and catalog availability, not every route or stop.
- A separate native HTTP run loaded Berlin-Spandau with the Gemini Roadcar
  (`Vehicles/[BP] Gemini/G1_B7_10.6m_ZF_Roadcar_FX06_NewDashGasket.bus`).
  It reached `ready` and `capture_ready=true`, reported 129 passenger routes,
  900 waiting passengers, and an empty `last_error`, then captured all six
  standard views and a manifest. Native OSC was enabled for 32 scripts, with
  no Lua selection or fallback observed and no error-level log entries. No HOF
  was selected: the timetable catalog remained empty, and the route-search log
  found zero complete routes and 45 partial prefix fallbacks. This validates
  startup/rendering for this map/bus pair, not timetable eligibility.
- A native HTTP run loaded Bowdenham V5 with the Gemini Arriva Sapphire
  (`Vehicles/[BP] Gemini/G1_B9_10.4m_ZF_Arriva_Sapphire_Gasket.bus`), reached
  `ready` and `capture_ready=true`, and completed six standard views plus a
  manifest. The captured state reported 98 passenger routes, 3 traffic
  vehicles, 1,984 waiting passengers, and an empty `last_error`. Native OSC
  was enabled for 32 scripts; no Lua selection or fallback was observed, and
  the log contained no error-level entries. No HOF was selected, so timetable
  compatibility remains unverified.
- A native HTTP run loaded Borzsony-Fictional with the Gemini Stagecoach
  (`Vehicles/[BP] Gemini/G1_B7_10.6m_ZF_Stagecoach_Standard_Gasket.bus`),
  reached `ready` and `capture_ready=true`, and completed six standard views
  plus a manifest. The captured state reported 105 passenger routes, 15
  traffic vehicles, 580 waiting passengers, and an empty `last_error`. Native
  OSC was enabled for 32 scripts; no Lua selection or fallback was observed,
  and the log contained no error-level entries. No HOF was selected, so this
  is not timetable validation.
- A native HTTP run loaded Bristol Airport with the Gemini Arriva Standard
  (`Vehicles/[BP] Gemini/G1_B9_10.4m_ZF_Arriva_Standard_Bonded.bus`), reached
  `ready` and `capture_ready=true`, and completed six standard views plus a
  manifest. The captured state reported 9 passenger routes, 31 traffic
  vehicles, 60 waiting passengers, and an empty `last_error`. Native OSC was
  enabled for 31 scripts; no Lua selection or fallback was observed, and the
  log contained no error-level entries. No HOF was selected, so timetable
  compatibility remains unverified.
- A native HTTP run loaded Cranleigh with the Gemini First Highbacks
  (`Vehicles/[BP] Gemini/G1_B9_10.4m_ZF_First_Highbacks_Bonded.bus`), reached
  `ready` and `capture_ready=true`, and completed six standard views plus a
  manifest. The captured state reported 88 passenger routes, 4 traffic
  vehicles, 1,252 waiting passengers, and an empty `last_error`. Native OSC
  was enabled for 31 scripts; no Lua selection or fallback was observed, and
  the log contained no error-level entries. No HOF was selected, so timetable
  compatibility remains unverified.
- A native HTTP run loaded DBC_Map with the Gemini First HX08
  (`Vehicles/[BP] Gemini/G1_B9_10.4m_ZF_First_HX08_Bonded.bus`), reached
  `ready` and `capture_ready=true`, and completed all six standard views plus
  a manifest. The state reported 163 passenger routes, no traffic vehicles,
  1,176 waiting passengers, and an empty `last_error`; the API timetable
  catalog was empty because no HOF was selected. Logs enabled native OSC for
  32 scripts, contained no `[ERROR]` entries, and showed no Lua selection or
  fallback. However, the run emitted 488 `[WARNING]` entries, including
  unimplemented attachment/animation operations, unknown scenery/model
  keywords, a zero-valued coin record in `Money/DBC_Dollar/DBC.cfg`, and
  itinerary-inaccurate AI route-prefix fallbacks (7 complete routes and 46
  partial fallbacks). The coin record's intended semantics are unresolved;
  this run validates startup/rendering only and is not warning-free or
  timetable-service validation.
- A native HTTP run loaded Express 91.06 with the Gemini First HX08
  (`Vehicles/[BP] Gemini/G1_B9_10.4m_ZF_First_HX08_Bonded.bus`), reached
  `ready` and `capture_ready=true`, and completed all six standard views plus
  a manifest. The state reported 113 passenger routes, 52 traffic vehicles,
  2,160 waiting passengers, and an empty `last_error`; no HOF was selected.
  Logs enabled native OSC for 32 scripts, contained no `[ERROR]` entries, and
  showed no Lua selection or fallback. They emitted 393 `[WARNING]` entries,
  including unsupported axle/ride behavior, unknown model/scenery keywords
  (`[collisionsmesh]`, `[noshadow]`, and `[texture]`), and unsupported model
  operations. This is startup/rendering evidence only, not warning-free or
  timetable-service validation.
- A native HTTP run loaded Yorkshire with the Gemini First HX08
  (`Vehicles/[BP] Gemini/G1_B9_10.4m_ZF_First_HX08_Bonded.bus`), reached
  `ready` and `capture_ready=true`, and completed all six standard views plus
  a manifest. The state reported 117 passenger routes, 2 traffic vehicles,
  1,072 waiting passengers, and an empty `last_error`; no HOF was selected.
  Logs enabled native OSC for map and vehicle scripts and showed no Lua
  selection or fallback. They contained 293 `[WARNING]` entries and two
  `[ERROR]`-level scenery-config skip diagnostics; the first identifies
  `Yorkshire_Lampost_Single.sco` line 32 `[shadow]` after an `[LOD]` boundary,
  where the parser has no active mesh, and the summary reports 13 skipped
  scenery-config diagnostics. Other warnings include unknown keywords and
  route-search results of one complete route plus seven partial prefix
  fallbacks.
  The placement/ordering semantics of that `[shadow]` marker remain
  unresolved, so this is not a clean asset or timetable validation.
- A native HTTP run loaded Project_Numazu with the Gemini First HX08
  (`Vehicles/[BP] Gemini/G1_B9_10.4m_ZF_First_HX08_Bonded.bus`), reached
  `ready` and `capture_ready=true`, and completed all six standard views plus
  a manifest. The state reported 27 passenger routes, 4 traffic vehicles,
  280 waiting passengers, and an empty `last_error`; no HOF was selected.
  Logs enabled native OSC for scripts, contained no `[ERROR]` entries, and
  showed no Lua selection or fallback. They emitted 80 `[WARNING]` entries,
  including 10 itinerary-inaccurate AI route-prefix fallbacks and unimplemented
  vehicle/passenger-cabin keywords. No complete AI route was found. This is
  startup/rendering evidence only, not timetable-service validation.
- A native HTTP run loaded London with the Gemini First HX08
  (`Vehicles/[BP] Gemini/G1_B9_10.4m_ZF_First_HX08_Bonded.bus`), reached
  `ready` and `capture_ready=true`, and completed all six standard views plus
  a manifest. The state reported 131 passenger routes, 5 traffic vehicles,
  2,260 waiting passengers, and an empty `last_error`; no HOF was selected.
  Logs enabled native OSC for scripts, contained no `[ERROR]` entries, and
  showed no Lua selection or fallback. They emitted 273 `[WARNING]` entries,
  including 26 itinerary-inaccurate AI route-prefix fallbacks (one complete
  route), unimplemented `anim_rot_x` animation operations, and unresolved
  scenery keywords. This is startup/rendering evidence only, not timetable
  service validation.
- Focused probes for model configuration, vehicle configuration, native script
  runtime, and nested model-root resolution pass.
- The vehicle parser now accepts presence-only `[registration_automatic]`
  records without consuming the next section, and ticket-sale interaction
  points with five numeric values and an optional animation-parent identifier.
  Signed coordinate variations are retained. The model parser also accepts the
  common two-value `[CTC]` form with an optional mode flag. Regression tests
  cover these forms.
- Constant-file values outside the finite runtime `float` range are now
  saturated to the nearest finite limit with an explicit warning. A focused
  probe covers both signs; four installed London Citybus variants using a
  `4e38` sentinel now audit as valid with that warning. Exact sentinel behavior
  relative to OMSI remains unverified.
- A `[couple_back]` record with no vehicle path and a `false` flag is now
  treated as an explicitly disabled rear coupling and reported as a warning.
  Two AEG companion configs no longer have a coupling parse error, but remain
  invalid because mass, bounding-box, and center-of-gravity data are missing.
- Scenery model configs now accept `[isshadow]`, which the model parser
  already retained and the scenery renderer uses for shadow-specific ambient
  handling. The focused model probe passes, and both an installed parked-car
  model CFG and its SCO audit as valid. Native scenery-shadow parity remains
  unverified.
- SCO `[maplight]` records now accept finite non-negative authored RGB
  intensities above one and `--` comment suffixes on numeric records. The
  scenery probe passes. The installed Berlin-300
  `bstg_neonlicht_2_gross.sco` audits valid with `[maplight]` RGB values
  `2.9, 2.9, 3` and radius `2`; it still reports unimplemented
  `[light_enh_2]`, `[nomaplighting]`, and `[detail_factor]` behavior. Separately,
  Berlin-300 `Lampe1.sco` exercises the `3.5--` inline-comment case. Native
  attenuation and visual parity remain unverified.
- `[matl_envmap_mask]` is now parsed, asset-validated, and carried through
  vehicle and scenery rendering. The installed Citaro Facelift UK model audit
  reports the tag recognized and active; a native HTTP scenario on BRT Berlin
  with `MB_O530GFL_Ecolife.bus` reached `ready` and `capture_ready=true`, then
  produced all six views and a manifest with an empty `last_error`. BotW 2.9
  with the E400 and selected `BoTW.hof` also reached ready and captured views;
  its runtime log reports the mask active in `TudorHouse1.sco`. Both scenarios
  had zero timetable lines/courses/trips. These smoke tests do not verify mask
  alpha blending against native OMSI; the focused Vulkan probe still fails
  before reaching the new mask assertions.
- The scenery-model-config parser now accepts zero-sized finite `[boundingbox]`
  dimensions, matching an installed sign-post record and the comparable
  openOMSI parser's treatment of size magnitudes. After rebuilding, the BotW
  HTTP scenario reached ready and captured all six views with an empty
  `last_error`; scenery-model-config skips decreased from 43 to 39. The
  installed-root config audit now reports 524 invalid and 3,116
  unsupported/unrecognized findings. Scenery model CFGs accept pre-mesh
  `[rendertype]` and `[fixed]` records for the following mesh; `[absheight]`
  is retained at object scope without requiring an existing mesh. This removed
  64 invalid files from the audit. The audit also sends 18,199 image-adjacent
  texture-surface CFGs through their existing parser rather than classifying
  them as unrecognized; this is audit coverage, not a change to texture
  runtime semantics. Zero-size boxes now fall back to usable first-LOD O3D
  collision geometry; a focused builder probe verifies the fallback rather
  than degenerate triangles. Bus-model bounds remain strictly positive to
  prevent overriding a validated BUS collision box with zero dimensions.
  Native OMSI collision parity remains unverified. A post-fix native HTTP run
  on BotW 2.9 with `E400_NWFB_fictional.bus` and selected `BoTW.hof` also
  completed: scenario job `job-1` and capture job `job-2` succeeded, producing
  all six views and a manifest with `ready=true`, `capture_ready=true`, and an
  empty `last_error`. Runtime logs confirmed the native OSC backend was enabled
  for map and vehicle scripts; no Lua selection/fallback or script compilation
  failure appeared in this run log. This remains a single map/bus scenario.

These are representative checks only; they do not certify every installed
asset or establish OMSI visual/behavioral parity.

## Corpus validation still outstanding

The configured OMSI installation contains 48 maps, 761 `.bus` files across 369
vehicle packages, and 79,988 `.sco` files across 274 scenery packages.

- **Maps:** The all-map asset scan has not produced a complete, successful
  report for all 48 maps. Reports produced so far exit with findings and state
  that transitive assets, runtime-selected variants, and some OMSI formats are
  not fully checked. The last combined report contains five maps: Bad
  Karlstein, Bad Kinzau 3, Baumgarten, Berlin 300, and Berlin-Gatow und Kladow.
  Focused HTTP and asset-check runs have since added evidence for representative
  map/bus pairs, but have not completed whole-corpus coverage. HTTP scenarios
  have not been run for every map. Direct `global.cfg` validation
  through `OpenBusConfigAudit` is explicitly reported as unsupported and
  deferred to map-asset validation and HTTP runtime checks; it is not evidence
  that any map passed. The full installation audit found 54 `global.cfg` paths,
  but classifies them as unsupported because it does not perform complete map
  loading. The Baumgarten `OpenBusMapAssetCheck` audit initially reported 2,223
  findings, including 1,706 false unsupported-keyword reports for `[pnt]`
  volume-curve entries that the sound runtime already implements. The validator
  now recognizes `[pnt]` only inside `[volcurve]`; standalone occurrences
  remain unsupported. The rerun reported 504 findings across 111 tiles and
  remains explicitly incomplete, including 216 unsupported-section findings
  such as timetable `path_2`, `newtour`, `priority`, and
  `profile_otherstopping`. This audit correction improves diagnostics but does
  not certify the map. The focused Berlin-Gatow asset scan checked 206 tiles
  and reported 4,756 findings, including 3,663 missing placed-object
  references, 474 unsupported sections, and 331 unsupported tile sidecars.
  Its output is also explicitly incomplete; examples of missing trees under
  `Sceneryobjects\Trees_MC` were absent from the installed asset tree. A recent
  Bad Karlstein scan checked 69 tiles and reported 1,376 findings, including
  1,163 unsupported sections. Of these, 802 `[collision]` warnings came from
  401 distinct SCOs, with each inline tag reported by both the SCO and model
  parsers. The native meaning is unresolved; see
  [INSTALLED_ASSET_SEMANTICS_UNVERIFIED.md](INSTALLED_ASSET_SEMANTICS_UNVERIFIED.md).
  The report is incomplete despite the separate successful Bad Karlstein HTTP
  capture. A recent Berlin-300 HTTP scenario job reached
  runtime-ready, but the application exited before state inspection or capture
  while drawing the static `Taxi3.o3d` scenery model with a negative specular
  channel. This
  persists with map AI and human traffic disabled; the unresolved material
  semantics are recorded in
  [INSTALLED_ASSET_SEMANTICS_UNVERIFIED.md](INSTALLED_ASSET_SEMANTICS_UNVERIFIED.md).
  Native compilation also rejects the Berlin-300 Soundbox OSC script's
  top-level statements; see
  [NATIVE_OSC_UNVERIFIED.md](NATIVE_OSC_UNVERIFIED.md).
- **Vehicles:** Only representative HTTP scenarios have been captured. A
  one-file-at-a-time audit completed all 761 installed `.bus` files: 641 were
  reported valid and 120 had validation findings before the `[CTC]` and ticket
  point compatibility fixes. The updated audit reports 657 valid and 104 with
  findings. The most common remaining finding groups (which overlap) are
  invalid default driver-camera indices (39 files),
  missing/invalid bounding boxes (26), missing variable/constant references
  (21), missing center-of-gravity values (19), mass findings (10), coupling
  records (4), and model-parent references (4). The prior six CTC and three
  ticket-point parsing findings no longer occur.
  The 39 camera-index findings are confined to configurations with a
  `[coupling_front]` point; 33 also define `[coupling_front_character]`, and
  their names include trailer/Beiwagen variants. This suggests that many are
  companion sections rather than standalone player vehicles, but does not
  certify their coupling or physics data. Thirty-seven have no other reported
  error; two Beiwagen configurations also lack positive mass. These findings
  remain unclassified for player use.
  Three type-0 truck records with descending beta endpoints are now retained
  with an explicit unsupported-coupling warning instead of being rejected;
  type-0 physics remains unsupported. Four type-1 records with descending
  endpoints remain errors because their exact OMSI sign/order semantics have
  not been verified. Other configurations may also be AI-only or trailers and
  are not proof that 104 player buses are broken; each finding still needs
  classification. The one-file mode avoided the prior whole-tree
  `OpenBusConfigAudit` heap-corruption failure, but a recursive package audit of
  `[Numazu_AI]Rainbow_Series` still crashes. Removing `[viewpoint]` from the
  model-CFG signature avoids misclassifying an engine sound CFG.
  Content-based passenger-cabin detection now routes those CFGs through the
  existing cabin parser instead of treating them as mesh models. Current
  package audits report 0 invalid files for MAN DL05 (73 files; 8 unsupported/
  unrecognized) and Gemini (102 files; 11 unsupported/unrecognized). Those
  remaining reports include passenger-path and sound CFG families, plus an
  unsupported MAN OSC script; they still require classification and parity
  work.
  Its `Model`, `sound`, and `Script System` subdirectories complete
  separately, including 34 valid OSC files in `Script System`. Per-package and
  per-subdirectory isolation and resolution/classification of the 104
  per-file findings are still required before the vehicle corpus can be
  considered audited. An HTTP job reporting `succeeded` is insufficient:
  each player-bus case must also report `capture_ready=true` and complete a
  capture. A diagnostic BRT Berlin scenario using `MAN_DL05` reached
  `capture_ready` and captured the standard views with map AI and human traffic
  disabled. No HOF was selected and its timetable catalog was empty, so this
  validates rendering only, not timetable eligibility. The same bus loaded on
  Berlin 300 but could not be captured because of the static scenery failure
  described above. The latest full-root audit reports 657 valid and 124 invalid BUS
  files; 20 of the invalid files are nested below `Sceneryobjects`, while the
  761 vehicle-folder files still have 657 valid and 104 with findings.
- **Scenery objects:** Full-root `OpenBusConfigAudit` now completes instead of
  terminating with heap corruption. The latest run scanned 110,644 files and
  54 map roots and reported 524 invalid and 3,116 unsupported/unrecognized
  entries. Its type totals include 80,854 valid and 382 invalid SCOs, 1,931
  valid and 18 invalid model CFGs, 657 valid and 124 invalid BUS files, 5,085
  valid OSC files, 332 passenger-cabin configs, and 18,199 valid
  texture-surface CFGs. The unsupported entries include 2,862 unrecognized
  CFGs, 54 map roots, and 200 unsupported OSC files; this is not complete map
  or runtime validation. A full-root rerun after UTF-8/Windows-1252 config-text
  normalization produced the same totals; its exit code remains nonzero because
  the invalid and unsupported findings are unresolved.
  Recent fixes removed 44 maplight and 160 scenery-model `[isshadow]`
  diagnostic errors. Remaining SCO findings include 85 missing `[model]`
  entries, 40 `[tree]` range errors, and 40 zero-valued `[crashmode_pole]`
  records. Their unresolved semantics are tracked in
  [INSTALLED_ASSET_SEMANTICS_UNVERIFIED.md](INSTALLED_ASSET_SEMANTICS_UNVERIFIED.md).
  Other missing variable/constant files and parser findings still require
  classification. The Haren runtime attempt also reported unknown `[depot]`,
  `[nocolission]`, and `[collisionsmesh]` tags in installed SCOs; they are
  cataloged without assuming aliases in
  [UNIMPLEMENTED_CONFIGURATION_KEYWORDS.md](UNIMPLEMENTED_CONFIGURATION_KEYWORDS.md).
  The HTTP API does not expose a way to instantiate each scenery object, so
  representative in-scenario validation remains necessary.
- **TODO backlog:** The backlog still contains unchecked and partial items.
  The current count is 12 unchecked and 159 partial items. Existing
  partial/unsupported behavior must not be changed to complete without
  implementation evidence and the required runtime checks.

## Evidence and follow-up

- Use [the HTTP API procedure](GAME_CONTROL_HTTP_API.md) for map and player-bus
  scenario checks. Record job status, `capture_ready`, and capture completion
  separately.
- Use [map implementation status](IMPLEMENTATION_STATUS_MAP.md),
  [vehicle implementation status](IMPLEMENTATION_STATUS_BUS.md),
  [scenery implementation status](IMPLEMENTATION_STATUS_SCENERY.md), and
  [configuration keyword status](UNIMPLEMENTED_CONFIGURATION_KEYWORDS.md) to
  distinguish active support from partial, ignored, or unsupported behavior.
- Previously observed runtime diagnostics include itinerary-inaccurate
  scheduled-route prefix fallbacks and passenger-stop matching warnings. Their
  impact must be evaluated against the selected map/vehicle pair; they are not
  proof that an unrelated timetable or traffic pipeline is invalid.
- Native OMSI comparisons are still needed for behavior whose exact semantics
  are undocumented or only partially implemented, including standalone
  material-item scope and other explicitly partial configuration features.
- Unresolved installed SCO value semantics are listed in
  [INSTALLED_ASSET_SEMANTICS_UNVERIFIED.md](INSTALLED_ASSET_SEMANTICS_UNVERIFIED.md);
  do not infer valid zero-value crash-pole behavior or tree parameter ranges
  from parser assumptions alone.
- The Berlin-300 native OSC compilation blocker is recorded in
  [NATIVE_OSC_UNVERIFIED.md](NATIVE_OSC_UNVERIFIED.md); do not infer a Lua
  fallback or an implicit frame block.

## Release exit criteria

1. Complete static checks for all installed maps, buses, and scenery objects,
   with every finding classified and actionable failures resolved or explicitly
   waived.
2. Complete HTTP scenario coverage for every map and bus configuration that can
   be exercised as a player vehicle; require `capture_ready=true` and a
   successful capture for each claimed player-bus validation.
3. Confirm native is used throughout and that native failures never silently
   switch a scenario to Lua.
4. Close every TODO item with implementation and verification evidence, or
   retain it as an explicit blocker rather than claiming release readiness.
