# Configuration keywords with incomplete support

This is a consolidated index of configuration keywords and record families
whose runtime behavior is known to be absent, parsed-only, partial, pending
validation, or otherwise unverified in OpenBus. It covers the gaps documented
in the family-specific status pages; it is not a catalog of every keyword in
OMSI.

**Partial** means that a known runtime behavior remains unimplemented.
**Pending Validation** means that validation evidence is still outstanding;
this status takes precedence over **Partial** when a row explicitly says its
behavior or parity is unverified. Any known implementation gaps remain
described in that row's details. **Parsed only** means that data is read or
retained without the corresponding runtime behavior. **Not implemented**
means no runtime behavior is provided. Details and validation boundaries are
in the linked status pages.

## Bus model CFG (`OPENBUS_MODEL_CONFIG`)

These are the known bus-model keyword gaps:

| Keyword(s) | Status | Details |
| --- | --- | --- |
| `[matl_bumpmap]`, `[matl_envmap]`, `[matl_freetex]`, `[matl_lightmap]`, `[matl_nightmap]` | Partial | Material loading and shader paths exist, but some controller, blending, binding, or visual-parity behavior remains incomplete. |
| `[matl_envmap_mask]` | Pending Validation | Vehicle and scenery materials load the mask and use its alpha to scale environment reflections; when absent, diffuse alpha is used. Native visual parity and representative-asset validation remain unverified. |
| `[matl_transmap]`, `[matl_alpha]` | Pending Validation | Transmap sampling and alpha mode 2 depth prepass work; transparent blending does not write depth, avoiding one glass pane occluding later panes. Mode-2 scenery without a transmap uses strict depth comparison so equal-depth transparent texels do not cover opaque foreground surfaces. Remaining native visual parity is unverified. |
| `[matl_item]` | Partial | Controller-based item selection works; independent texture replacement and full native item scope do not. |
| `[CTC]`, `[CTCTexture]` | Pending Validation | `[CTC]` accepts the common two-value template-name/texture-directory form and an optional non-negative integer mode flag; startup paint selection maps CTI slots through `[CTCTexture]` defaults to mesh textures, including a matching default paint when available. CTI `[setvar]` values apply before script initialization. Mode-flag semantics and representative asset parity remain unverified; metadata is serialized. |
| `[texchanges]`, `[newtexchangemaster]`, `[entries]` | Partial | Variable-length payloads are retained in source order and serialized. `[entries]` validates its non-negative count against nonblank payload lines; counts for the other records and replacement selection are not implemented. |
| `[rendertype]` | Unsupported in bus models | The keyword is restricted to scenery-object model contexts. |
| `[fixed]`, `[absheight]` | Partial | Only documented subsets of their model-family transform behavior are active. |
| `[light_enh]`, `[light_enh_2]`, `[spotlight]` | Partial | Enhanced-light billboards support controller brightness, alpha masks, and base directional/cone behavior; flags and fog remain incomplete. `[spotlight]` retains twelve parameters and renders approximate script-selected beams; native beam, attenuation, and shadow parity remain unverified. |
| `[smoke]` | Partial | Nineteen authored fields are retained and serialized; no exhaust or particle system is created. |
| `[VFDmaxmin]` | Partial | Six visibility-bound values and the optional context flag are retained; they do not affect rendering, and their coordinate ordering is unverified. |
| `[detail_factor]` | Pending Validation | Positive values scale projected-size fading for map scenery and the vehicle-part threshold for reflection visibility; whole-vehicle visibility and native parity remain unimplemented or unverified. |
| `[tex_detail_factor]` | Partial | A positive finite factor reaches Diligent vehicle material sampling as `log2(factor)` mip LOD bias; native texture-switch parity and the non-Diligent path are unverified. |
| `[origin_from_mesh]` | Pending Validation | Source transform metadata supplies the pivot when available; otherwise the parsed mesh bounds center is used. Native pivot parity remains unverified. |
| `[texttexture]`, `[texttexture_enh]` | Pending Validation | Dynamic surfaces, alignment modes 0–5, grid vertical alignment, font alpha masks, center/right OFT alignment accounting for inter-glyph spacing, widest-line `TextLength` for `@`/newline-separated strings, uppercase retry for missing lowercase OFT glyphs with matching `TextLength` lookup, UTF-8 codepoint decoding in authored-font drawing and measurement, Latin-1 glyph lookup and single fallback for unsupported codepoints, question-mark/first-defined fallback for other missing OFT glyphs, Latin-1-range UTF-8 OFT glyph identifiers, UTF-8/degree/`@`/lowercase/common ASCII and typographic punctuation/selected-accented-Latin-1/German-umlaut/`ß`/selected-currency/legal/mathematical-symbol/directional-arrow/punctuation-dot/common-Unicode-space/selected-Greek-letter/micro-sign handling in the 5x7 fallback, and OFT/bitmap reload on text refresh or script-font use work; exact native spacing-aware alignment and `TextLength` parity, other missing-glyph behavior, and broader fallback glyph coverage remain unverified/incomplete. Same-size asset edits with unchanged timestamps may be missed. |
| `[illumination_interior]`, `[interiorlight]` | Pending Validation | Point-light shading and metadata serialization work, but controller integration and native intensity parity remain incomplete or unverified. |
| `[mouseevent]` | Partial | Vehicle picking and basic event transitions work; configurable key maps and scenery-object dispatch are incomplete. |
| `[terrainmapping]` | Partial | Variable-length payloads are retained verbatim and serialized; terrain/material rendering is not implemented. |
| `[Scheiben]` (animation operation) | Unsupported | Recognized as an unsupported animation operation and reported at INFO; no runtime behavior is provided. |

See [BUS and bus-model status](IMPLEMENTATION_STATUS_BUS.md#bus-model-cfg)
and [scenery status](IMPLEMENTATION_STATUS_SCENERY.md) for full limitations.

## Vehicle BUS file

| Keyword(s) | Status | Details |
| --- | --- | --- |
| `[fixed]`, `[scriptshare]` | Parsed only | Marker presence is retained; BUS-level fixed/static selection and shared-script semantics are not applied. |
| `[view_schedule]`, `[view_ticketselling]` | Partial | Camera markers and labelled view indexes are retained, including repeated entries; runtime selection behavior remains unimplemented and is diagnosed. |
| `[friendlyname_inv]` | Parsed only | Its three strings are retained separately; native lookup and selection behavior is not implemented. |
| `[couple_front]` | Parsed only | Its two payload strings are retained verbatim; native front-coupling behavior is not implemented. |
| `[cog]` | Pending Validation | Its z coordinate supplies the CG height when `[schwerpunkt]` is absent. `[schwerpunkt]` takes precedence with a warning on disagreement; nonzero x/y offsets are retained and warned about but not applied. Native precedence remains unverified. |
| `[rollwiderstand]`, `[ai_deltaheight]`, `[sound_ai]` | Pending Validation | Working subsets exist; native physics, placement, and AI audio parity remain unverified. |
| `[rot_pnt_long]` | Pending Validation | With `[inv_min_turnradius]`, the coordinate affects the steering-joint limit using the distance from the steerable axle (minimum 1 m; angle clamped to 10-60 degrees); absent values preserve the wheelbase fallback. Native parity remains unverified. |
| `[rowdy_factor]`, `[sinus]`, `[rail_body_osc]` | Parsed only | Their two, three, and seven numeric inputs are retained respectively; native value transformations and runtime behavior are not implemented. |
| `[contact_shoe]` | Parsed only | The bounded byte/four-float/byte record is retained; generated script-variable bindings and rail/trolley contact behavior are not implemented. |
| `[boogies]` | Unsupported | Explicit diagnostics; native parsing is gated by a global setting, and bogie behavior is absent. |
| `[ai_brakeperformance]`, `[ai_veh_type]` | Parsed only | Values are retained as metadata; family-specific AI behavior is absent. |
| BUS/vehicle `[new_attachment]` | Out of scope | Explicit diagnostics; vehicle attachment behavior is not applied. |
| `[coupling_front]`, `[coupling_back]`, `[coupling_front_character]`, `[couple_back]` | Pending Validation | Type-1 rear sections are automatically spawned for player buses, placed from authored anchors, synchronized in physics, rendered from their ODE pose, and removed/recreated with the lead bus. Scheduled map AI buses also load and render a paired type-1 rear section whose placement follows route bends from the coupling anchors and mirrors basic movement/signaling variables. AI sections remain kinematic and do not use ODE articulation; AI collision sweeps and spawn clearance include the rear footprint, while following/headway and junction-occupancy decisions still use lead-section geometry. The player rear has no independent drive or steering; its physics braking and suspension consume its own section's script variables. Alpha/yaw and beta/pitch axis mapping is an OpenBus interpretation; native parity is unverified. Type 0 truck joints remain absent. Installed AEG comments label the `[couple_back]` boolean `reverse`, but the installed `.bus` scan found no `true` records, so reverse-orientation behavior remains unimplemented and unverified. |
| `[couple_front_open_for_sound]` | Partial | Parsed as a marker; a spawned player rear section follows the player's interior/exterior sound viewpoint. AI coupling propagation, separate listener behavior, and native gain/timing parity remain unverified. |
| `[control_cable_front]`, `[control_cable_back]` | Partial | Matching active cables transfer between uniquely referenced, already-loaded vehicles, including a spawned player rear section. Coupling-variable gates use `>0.5`, matching the installed AEG example's comment and tested at `0.75`/`0.5`. Rear physics consumes its section's axle-brake and spring-factor script outputs; no direct cable-to-axle mapping is implemented. |
| `[registration_automatic]`, `[registration_free]`, `[kmcounter_init]` | Partial | Registration selection/number seeding exist. `[registration_automatic]` accepts presence-only and optional-prefix forms. `OPENBUS_ODOMETER_MODE` supports a global shared counter (default), raw distance per `.bus` model, or per-model distance plus `[kmcounter_init]`. Global and model counters persist separately without fleet/registration identities. Full selection UI parity remains incomplete. |

The complete configurable input map and vehicle-family-specific view systems
also remain incomplete. See [BUS status](IMPLEMENTATION_STATUS_BUS.md).

## Passenger-cabin and path CFGs

| Keyword(s) / behavior | Current gap |
| --- | --- |
| `[linkToNextVeh]`, `[linkToPrevVeh]` | Type-1 articulated lead/trailer buses share seats and passenger service, with reciprocal cabin points connecting section-local paths in both directions. Native tag parity and live in-game validation remain unverified. |
| `[noticketsale]` | Partial; ticket selection can route a passenger to the first configured `[stamper]` and back, but hand/ticket animation and native stamping behavior are absent. |
| `[pathpnt]`, `[pathlink]` extended fields | Basic paths, directed links, and type-1 cross-section traversal are active; extended point/link fields and room-height behavior beyond current support remain incomplete. |
| `[stepsoundpack]` | Authored packs are selected per passenger path link and played as spatial one-shot footsteps during movement. Pack timing and sample rotation are OpenBus approximations; exact native cadence and floor/region selection remain unverified. |
| `[ticket_sale_money_point]`, `[ticket_sale_change_point]` | Partial; the five-field legacy records now supply xyz positions and signed x/y variations to the existing passenger transaction and coin-placement paths. Installed MAN SD200/SD202, Enviro400, and Hamburg cabin comments and records establish this layout. Only the `_2` forms read an optional animation-parent identifier. Coordinate variations, physical payment, and native visual parity remain unimplemented or unverified. |
| Passenger mass and seated-human rendering | Partial; seated riders render in their owning articulated section, and authored `.hum` mass values affect player-bus total mass and combined center of gravity at section-local seat positions. Human inertia and live physics parity remain unverified. |
| Ticket requests, cash/card transactions, ticket-selling UI, coin dispensing | Partial; ticket eligibility/selection, simulated cash/change gating, and passenger movement to configured sale/money/change/stamper points are implemented, and ticket/coin records feed script macros. Money/change points retain xyz position, signed x/y coordinate variations, and an optional animation-parent mesh identifier; the variations and parent are not yet applied. Physical money transfer, ticket-selling UI, hand/ticket animation, and animated/audible coin output remain absent. |
| HOF, stop-announcement, arrival-board integration | Not implemented; generic HOF and route lookup macros retain placeholder behavior. Scheduled AI bus scripts receive profile-based arrival/departure times and route-based delay. `GetTTTerminusIndex` returns the zero-based index of the last mapped stop on that bus's route, or `-1` when no stops are mapped. |

See [BUS and passenger/path status](IMPLEMENTATION_STATUS_BUS.md#passenger-cabin-and-path-cfgs).

## Map, terrain, road, and traffic configuration

| Keyword(s) / data | Status | Details |
| --- | --- | --- |
| `[groundtex]` and per-tile `.map.<index>.dds` | Pending Validation | Base/detail textures and alpha masks render; seasonal selection and some source-index conventions remain unverified. |
| Image-adjacent texture CFG `[puddles]`, `[moisture]`, `[surface]`, `[NightMapMode]` | Partial | Night-map modes 0-4 override the scenery material schedule. Puddle/moisture markers and byte-range surface types feed approximate road grip/shading; other surface physics and native schedule variation remain incomplete. |
| Global metadata such as `[description]`, `[NextIDCode]`, `[worldcoordinates]`, `[dynhelperactive]`, `[realrail]`, `[LHT]`, `[AIPriorityScheduled]`, `[backgroundimage]`, `[mapcam]`, `[moneysystem]`, `[ticketpack]`, `[repair_time_min]`, `[years]`, `[realyearoffset]`, `[standarddepot]`, and traffic-density records | Partial | Many values are retained or used, but complete native semantics, density units/interpolation, and related rendering/UI behavior are not implemented or verified. Absolute paths in the second `[backgroundimage]` field are checked as image dependencies using installed-map examples; relative path resolution and rendering remain unsupported. Automatic player HOF selection prefers a usable installed HOF matching `[standarddepot]`, with selected-bus or route-match disambiguation; missing/ambiguous names warn and fall back to existing automatic matching. Manual and no-HOF choices remain available. `[AIPriorityScheduled]` defaults to 1, validates 0..255, and limits scheduled road-bus departures by their aligned `.ttl [priority]`; this does not affect human population. |
| `[aigroup_2]`, `[aigroup_depot]`, traffic groups, `.ttl`, `.ttp`, `.hum` and related AI data | Partial | Supported route/population subsets work; scheduled bus departures follow the configured priority ceiling and lower-numbered eligible routes get first pool allocations. Exact native scheduling parity, scheduled route coverage, human animation, and several human fields remain incomplete. |
| Human `[links]`, `[walk_param]`, `[seatheight]`, `[voice]`, `[mass]`, `[age]` | Pending Validation | Pedestrian O3D weights map through the OMSI `-2` to `-14` 13-bone layout. Repeated identical records are deduplicated and distinct named bones bound to the same slot are combined. Invalid indices are diagnosed; conflicting or unbound influences invalidate the affected vertices. Those vertices and coincident seam vertices use inferred weights while other valid authored weights are retained. Gait remains approximate, and representative native visual parity remains unverified. Seated passenger `[mass]` contributes to player-bus physics at authored seat positions. Human `[seatheight]` applies an inverse vertical correction during seating. Human voice and age behavior remain incomplete. Generic vehicle and scenery skeletal skinning remains unsupported. |
| `[rule]`, `[kill_rule]` | Partial | Traffic restrictions and density subsets work; overtaking and complete native category/density behavior do not. |
| `[object]`, `[spline]`, `[spline_h]` | Partial | Supported placement and road subsets work; Chrono overrides, some placement semantics, and full geometry/material parity remain incomplete. |
| `[splineAttachement]`, `[splineAttachement_repeater]`, `[attachObj]`, `[new_attachment]` | Pending Validation | Basic linked placement/attachment behavior works; unresolved chains, repeater-master lookup, script behavior, and some attachment cases remain unsupported or unverified. |
| `[varparent]` | Parsed/validated only | Editor references are checked, but scenery script-variable inheritance is not evaluated. |
| `[spline_terrain_align]`, `[spline_terrain_align_2]` | Provisional / parsed only | The first is an approximation; the second is retained but not applied to geometry. |
| `[variable_terrain]`, `[variable_terrainlightmap]` | Parsed only | Runtime terrain edits and dynamic lightmap generation remain unimplemented. Static `.map.LM.bmp` rendering is a separate OpenBus approximation. |
| Tile `[terrain]` / `.map.terrain` | Partial | Static terrain sidecars render; dynamic terrain variants are not implemented. A tile without its sidecar has no terrain mesh. |
| `[water]` / `.map.water` | Provisional visual rendering | Sidecar surfaces render as translucent tile-wide quads and low road lanes are excluded; vehicle collision, multiple surfaces per tile, exact material/opacity, and native visual parity are not implemented or verified. |
| Road-profile `.sli` records `[texture]`, `[matl]`, `[profile]`, `[profilepnt]`, `[path]`, `[halfcantwidth]`, `[heightprofile]` | Pending Validation | Static road-strip rendering, path metadata, and cant handling support subsets. Same-name, zero-index `[matl]` records resolve to the existing profile texture; custom material aliases/indexes and native visual/unit parity remain incomplete or unverified. |
| Scenery-object `.sco` `[path]` | Partial | Geometry, path type, width, and linked traffic signals are used; the final two numeric fields are read but not used by the runtime. |
| Chrono `[selobject]`, `[selspline]`, `[delete]`, `[typ]`, `[relabel]` | Partial / not implemented | Source data can be retained, but date selection and variant application are absent. |
| `[traffic_lights_group]`, `[traffic_light]`, `[phase]`, `[traffic_light_stop]`, `[traffic_light_jump]`, `[use_traffic_light]`, `[approachdist]` | Pending Validation | Fixed-cycle schedules, native-format conditional stops/jumps, selected-time cycle initialization, and request-distance handling exist. Native stop-line fidelity, model lamp animation, and full OMSI parity remain unverified. |
| `.map.LM.bmp` | OpenBus static terrain-lightmap approximation | Sidecar images are bound to terrain layers with grid-normalized UVs and follow environment brightness; native semantics are unverified. |
| `.map.terrain_0.rdy` | Inventoried only | Paths/presence are detected; payloads are not decoded or applied. |

See [map status](IMPLEMENTATION_STATUS_MAP.md) for individual behavior and
validation notes.

## Scenery-object configuration

| Keyword(s) / behavior | Status | Details |
| --- | --- | --- |
| `[LOD]` scenery model parts | Pending Validation | Nonzero LODs render using the vehicle threshold mapping; unusual threshold layouts and installed-scene parity remain unverified. |
| `[tree]` | Partial | Crossed textured preview cards are used instead of full vegetation/helper-mesh behavior. |
| `[varparent]` | Parsed/validated only | Editor references are checked; scenery script-variable inheritance is not evaluated. |
| `[script]` and model animation/material directives | Partial | Basic script frames, visibility, and dynamic surfaces work; scripted mesh animation, full material changes, sound callbacks, and scenery mouse events do not. |
| `[matl_lightmap]`, `[alphascale]` | Pending Validation | Base and selected item lightmaps and per-placement controllers work; alpha-scale item selection and native visual parity remain unverified. |
| `[matl_bumpmap]` | Pending Validation | Base materials use the shared normal-map shader and configured strength; native bump/parallax and dynamic material-item behavior remain unverified. |
| `[matl_envmap]` | Pending Validation | Base materials render spherical reflections with the vehicle opacity factor; dynamic material-item behavior and native visual parity remain unverified. |
| `[matl_envmap_mask]` | Pending Validation | Vehicle and scenery materials load the mask and use its alpha to scale environment reflections; when absent, diffuse alpha is used. Native visual parity and representative-asset validation remain unverified. |
| `[matl_nightmap]`, `[matl_change]`, `[matl_item]` | Partial | Base and script-selected item nightmaps and lightmaps render; automatic night scheduling and selection of other item modifiers are not implemented. |
| Per-mesh `[shadow]` | Implemented with fallback; ordering caveat | Explicit markers select which mesh batches cast shadows; assets without markers retain the existing all-eligible-mesh behavior. The Yorkshire `Yorkshire_Lampost_Single.sco` places `[shadow]` after an `[LOD]` record and before another `[mesh]`; the parser reports that no mesh is active, and the map log aggregates 13 scenery-model-config diagnostics as skipped. The effect on those assets and intended target of this ordering are unresolved. |
| `[spline_terrain_align]` | Provisional | Placement tilt follows sampled terrain normal; exact behavior is unverified. |
| `[collision_mesh]`, `[boundingbox]`, `[nocollision]` | Partial | O3D/X collision subsets work; complete attached/repeater and collision semantics remain incomplete. |
| `[collision]` | Unresolved installed keyword | Bad Karlstein references 401 scenery objects containing this tag; the audit reports it as unknown in both SCO and inline model contexts. The available [SCO format reference](https://openomsi.org/docs/formats/scenery-objects-sco/) lists `[collision_mesh]` and `[nocollision]`, but not `[collision]`. Do not infer that it aliases `[fixed]` or either collision mechanism without native evidence. |
| `[depot]` | Unresolved installed keyword | An empty marker appears in `Sceneryobjects\Haren_Obj\Dummy.sco` after `[petrolstation]`; it also appears in the London Add-On `CamberwellGarage.sco`. Its editor/runtime meaning is unknown; do not treat it as a generic depot feature without evidence. |
| `[nocolission]` | Unresolved installed spelling | Seen in installed SCOs including `Oberpfalz 3D\Weyershausen2\G8.sco`. It resembles `[nocollision]`, but the misspelled form is not assumed to be an alias. |
| `[nocollison]` | Unresolved installed spelling | Seen in London Add-On scenery objects. It resembles `[nocollision]`, but the misspelled form is not assumed to be an alias. |
| `[collisionsmesh]` | Unresolved installed keyword | `Steven Objecten\SK_schuurtje_1.sco` supplies a mesh filename under this tag. Do not assume it aliases `[collision_mesh]` or the separate recognized-but-ignored `[collisionmesh]` spelling. |
| `[surface]` | Partial | Surface scenery can contribute collision geometry even when `[nocollision]` is also present; surface-type/friction behavior is not derived from this flag. |
| Scenery-model `[isshadow]` | Pending Validation | The marker is retained and selects the shadow-specific ambient path for scenery batches. Vehicle ground-shadow projection is separate; exact scenery appearance and native parity remain unverified. |
| `[crashmode_pole]` in SCO or external scenery model CFG | Partial | Finite positive resistance and break-angle values drive kinematic bending/breaking; model-config values apply when the SCO omits them. Hinge/fall dynamics and broad asset parity are incomplete. |
| `[complexity]` | Pending Validation | Authored complexity levels can be filtered by `visibility.scenery_complexity_limit` in graphics preferences; the default `all` preserves every object. Hidden visual placements are skipped before asset preparation, while untagged objects and map traffic-path data remain available. Native setting-level parity and runtime impact remain unverified. |
| Scenery-object `[NightMapMode]` | Implemented with timing approximation | Modes 0/1 use weather-following/always-on night maps; modes 2/3/4 apply residential/commercial/school suppression hours. Image-adjacent texture-CFG modes override the object schedule; native timing variation is not reproduced or verified. |
| `[maplight]` | Pending Validation | Scenery placements create tile-indexed point lights that are selected for active views and uploaded for GPU shading, with strength following environment brightness. Finite non-negative authored RGB intensities above one and `--` comments on numeric records are accepted. Runtime lightmap generation, native attenuation, and visual parity remain unverified. |
| `[rendertype]` | Pending Validation | Render-pass routing works for supported values; precedence and native ordering parity are unverified. |
| `[terrainmapping]` | Not implemented | Terrain/material mapping is not handled by the shared model-config loader. |
| Project_Numazu compatibility records in `.sco` / `model.cfg` | Recognized, not applied | `[LightMapMapping]`, `[crossingproblem]`, `[matl_noZread]`, `[particle_emitter]`, `[PS_attachTo]`, `[detail_factor]`, `[sound]`, `[joinable]`, `[collisionmesh]`, `[splinehelper]`, `[mass]`, `[momentofintertia]`, `[newanim]`, `[matl_allcolor]`, `[light_enh_2]`, `[nomaplighting]`, `[petrolstation]`, `[CTC]`, `[CTCTexture]`, `[VFDmaxmin]`, `[illumination_interior]`, `[smoke]`, and `[tex_detail_factor]` are recognized and skipped where the current loader has no behavior for them. |
| Scenery sound and mouse-event dispatch | Not implemented | Playback/callbacks and scenery-object interaction are not connected. |

See [scenery status](IMPLEMENTATION_STATUS_SCENERY.md).

## Additional installed-keyword findings

The Baumgarten validation process emitted these additional unhandled-tag
warnings while initializing installed assets. Names are grouped by their
reported configuration context; no semantics or aliases are inferred:

| Keyword(s) / context | Status | Details |
| --- | --- | --- |
| `[achse_inertia_inv]` in vehicle axle blocks | Parsed only | The value and native default are retained; current physics does not consume it. |
| `[setbone]` in model CFG | Not implemented | Generic model bone bindings are not applied. |
| `[Warnblinker]` in model animation | Not implemented | The animation operation is not applied. |
| `[Panellights]` in model animation | Not implemented | The animation operation is not applied. |
| `[anim_rot_x]` in model animation | Not implemented | The animation operation is not applied. |
| `[LIGHT]` in model/SCO attachments | Not implemented | The attachment operation is not applied; its placement and light behavior remain unverified. |
| `[noshadow]` in model CFG and SCO | Unresolved installed keyword | Observed in DBC_Map assets; no shadow-control semantics or alias are assumed. |
| `[texture]` in model CFG and SCO | Unresolved installed keyword | Observed in Express 91.06 assets; no relationship to existing material texture records is assumed. |
| `[pos_x]` in model animation | Not implemented | The animation operation is not applied; its animation semantics are distinct from the scenery attachment coordinate record. |
| `[matl_texaddress_clamp]`, `[mat1_nozwrite]` in SCO materials | Unresolved installed keywords | Observed in Yorkshire assets; `[mat1_nozwrite]` is not assumed to alias `[matl_noZwrite]`. |
| `[collision-mesh]`, `[collison_mesh]`, `[collsion_mesh]` in SCO/model CFG | Unresolved installed spellings | Observed in Yorkshire assets; none is assumed to alias `[collision_mesh]` or another spelling. |
| `[animparent]` in SCO, `[registration_free]` in SCO records | Unresolved installed keywords | Observed in Yorkshire assets; no animation-parent or registration semantics are inferred. |
| `[pos_x]`, `[pos_y]`, `[dir_x]`, `[dir_y]`, `[up_x]`, `[up_y]` in scenery-object attachments | Not implemented | Attachment operations are not applied; coordinate and direction semantics remain unverified. |
| `[path_2]` in spline profiles | Parsed only | The native parser shares five fields with `[path]` and reads a sixth float. Native code copies this float into the path object and uses its negative arctangent in a Z-rotation when constructing a path transform. OpenBus retains six fields and reports unsupported behavior; it does not add these paths to the runtime graph because complete orientation and mirroring behavior remain unverified. Ordinary paths retain their authored indices across intervening `[path_2]` records so path rules address the intended paths. |
| `[patchwork_chain]` in spline profiles | Unsupported | Retained as an unsupported directive; texture behavior is not established. |
| `[rail_enh]`, `[signal]`, `[switch]`, `[switchdir]`, `[terrainhole]`, `[third_rail]`, `[triggerbox_new]`, `[triggerbox_setreverb]` in scenery objects | Unresolved installed keywords | Observed in installed rail/scenery assets; behavior and relationships are not established. |

### Native AI-list settings

The static compatibility audit identified these native AI-list settings.
OpenBus implements low-list selection and a bounded scheduled-road-bus priority
subset:

| Setting | Native behavior established so far | OpenBus status |
|---|---|---|
| `[AIPriorityScheduled]` | Defaults to one, is checked against an upper bound of 255 before storage as a byte, and bounds an ordered pass over schedule-record priority bytes. Native `[priority]` parsing writes that byte from `.ttl`; the scheduled pass reaches road-vehicle creation. Human population updates are separate, and no train creation path was established by this trace. | **Active subset**; defaults to 1, validates 0..255, filters scheduled bus departures by `.ttl [priority]`, and gives lower-numbered eligible routes first bus-pool allocations. Exact native allocation and runtime parity remain unverified. |
| `[useLowAIList]` | A presence-only marker enables low-list preference; the native writer emits it only when the stored flag is enabled. Selection checks available standard or low AI-list variants in the observed precedence order. | **Implemented subset**; marker parsing, four-file precedence, existence fallback, and focused regression coverage are present. Native behavior outside the observed precedence remains unverified. |

OpenBus's main map AI-list load applies `[useLowAIList]` selection; its
separate Chrono path can parse a supplied update list. The scheduled-priority
subset applies only to OpenBus scheduled road buses; human population and
unimplemented train runtime are not affected. The installed OMSI corpus
contains both low and Chrono-updated AI-list files.

These AI-list settings are input-compatibility gaps, not part of the
intentional difference in AI route-choice or motion algorithms. OpenBus route-
rule `[trafficdensity]` and its unscheduled-density loader are separate from
the global curves. The global `[trafficdensity_road]` and
`[trafficdensity_passenger]` sections are parsed and applied to fixed-base
road/human population targets, with human changes managed through a
preallocated actor pool. `[AIPassFactor]` now defaults to 100 and scales the
sampled passenger curve as a percentage for initial and live population targets.
`[AIMaxCountRandom]` likewise scales the selected road-density sample for
initial/live target sizing and startup-pool reservation; its absent-tag native
default is unverified and OpenBus uses a neutral fallback of 100. This is only
a partial analogue: native passenger group/state association and seat-reservation
behavior, curve validation, endpoint policy, and missing-data behavior are not
fully matched. Global road/passenger curves now average the values of adjacent
points with equal timestamps, matching the traced native behavior. Native `unsched_trafficdens.txt`
and OpenBus's same-named input both represent group-specific density schedules;
the weekday/Saturday/Sunday classes align. OpenBus reads valid exact-date
`[holiday]` records from `Holidays.txt` and selects the Sunday class for those
simulation dates, including date rollover. Date-range `[holidays]` records are
diagnosed but not applied because their native density effect is unverified.
OpenBus also ignores points without a preceding `[set_day_of_week]` and
preserves first-populated-class ordering for overlapping masks.
`OpenBusMapUnscheduledTrafficDensityProbe` covers omitted masks, explicit mask
zero, class-specific overlaps, empty curves, exact-date holidays, and date
rollover. Downstream group-factor/actor-count effects still need validation.

Other warnings in that process included repeated empty `[matl_transmap]`
records, map timetable-origin diagnostics, and a small set of missing
`Kennz.bmp` texture lookups. Their owning assets and remaining impact still
need corpus-wide classification. The DBC_Map HTTP run also confirmed these
attachment and animation gaps in loaded assets and observed a zero-valued
`[coin]` entry in `Money/DBC_Dollar/DBC.cfg`; the currency record's intended
semantics remain unresolved.

## Sound configuration and audio data

| Keyword(s) / behavior | Status | Details |
| --- | --- | --- |
| `[sound]`, `[trigger]` | Active subset | Playback works for configured/known triggers; unknown authored triggers are logged and do not play. |
| `[loop]`, `[looped]`, `[noloop]`, `[viewpoint]` | Active subset | Basic loop and view masks work; full native channel/ownership behavior is not established. |
| `[3d]` | Pending Validation | Source position and maximum distance are used, including for independent ambient definitions sharing a file; complete spatialization and attenuation parity are unverified. |
| `[volcurve]`, `[pnt]` | Pending Validation | Named curves use script variables for triggered and ambient sounds, including updates to active player and AI voices. Special-curve and complete controller semantics remain unverified. |
| `[conditionSingle]` | Active subset | Single-variable comparisons work; complex condition/group logic is absent. |
| `[loopsound]` | Partial | Ambient loops support a subset of the configured control/curve/condition fields. |
| Start/loop/end filename families and same-file retrigger | Heuristic / partial | Filename pairing is heuristic; exact native retrigger behavior is unverified. |
| Compressed audio such as Ogg Vorbis or MP3 | Not implemented | The current decoder supports WAV PCM and 32-bit IEEE-float data only. |

See [audio status](IMPLEMENTATION_STATUS_AUDIO.md).

## Runtime diagnostics

Known-but-ignored tags are logged at INFO, once per format and keyword, with an
example file and line. Truly unknown tags remain warnings, also emitted once
per format and keyword, so repeated scenery assets do not flood `game.log` or
delay startup with redundant flushes. The exact set depends on the files being
loaded. The absence of a warning does not imply complete runtime or
OMSI-compatible behavior: unsupported and partially applied keywords are
documented above. Unsupported timetable trip files and system-macro fallback
results, unlocated player-timetable stops, unknown sound triggers, and
approximate human skinning fallbacks are informational; missing trip references
and malformed configuration records remain warnings.
