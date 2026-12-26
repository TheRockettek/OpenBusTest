# BUS and bus-model configuration: incomplete support

Scope: the vehicle `.bus` file, its model CFG, and the passenger-cabin/path files referenced by it. The lists below focus on known incomplete or absent behavior; they are not a list of all supported records. Core vehicle loading, model assembly, animations, wheel configuration, cameras, and the current MAN DL05/E400 paths are active.

## BUS file (`.bus`)

| Keyword / family | Status | Current boundary |
| --- | --- | --- |
| `[fixed]`, `[scriptshare]` | Parsed only | Marker presence is retained; fixed/static selection and shared-script semantics are not applied. |
| `[view_schedule]`, `[view_ticketselling]` | Partial | Parameterless markers retain the preceding driver-camera index; labelled index records and repeated entries are also retained. Runtime schedule/ticket view selection is not implemented. |
| `[friendlyname_inv]` | Parsed only | Its three strings are retained separately; native lookup and selection behavior is not implemented. |
| `[couple_front]` | Parsed only | Its two payload strings are retained verbatim; native front-coupling behavior is not implemented. |
| `[cog]` | Partial | Its z coordinate supplies the physics height when `[schwerpunkt]` is absent. OpenBus gives `[schwerpunkt]` precedence and warns on disagreement; nonzero x/y offsets are retained and warned about but not applied. Native precedence is unverified. |
| `[rollwiderstand]` | Active subset | A non-negative authored force in newtons opposes longitudinal motion; negative values are rejected, and when absent the previous mass-scaled OpenBus fallback is retained. Native OMSI physics parity remains unverified. |
| `[rot_pnt_long]` | Partial | When `[inv_min_turnradius]` is present, the authored longitudinal point sets the steering-joint limit using its distance from the steerable axle (minimum 1 m; angle clamped to 10-60 degrees). Without it, the existing wheelbase-derived limit is preserved. Native parity remains unverified. |
| `[ai_deltaheight]` | Active subset | Applied as a vertical offset to AI vehicle placement, including map-route updates; player vehicles are unchanged. Native OMSI sign/unit parity still needs live validation. |
| `[rowdy_factor]`, `[sinus]`, `[rail_body_osc]` | Parsed only | Their two, three, and seven numeric inputs are retained respectively; native value transformations and runtime behavior are not implemented. |
| `[contact_shoe]` | Parsed only | The bounded byte/four-float/byte record is retained; generated script-variable bindings and rail/trolley contact behavior are not implemented. |
| `[boogies]` | Unsupported | Recognized with explicit diagnostics; native parsing is gated by a global setting, and bogie behavior is absent. |
| `[ai_brakeperformance]`, `[ai_veh_type]` | Parsed only | The five braking values and bounded category value are retained as metadata; AI braking/category behavior is not implemented. |
| BUS/vehicle `[new_attachment]` | Out of scope | Recognized with explicit diagnostics; vehicle attachment behavior is not applied. |
| `[coupling_front]`, `[coupling_back]`, `[coupling_front_character]`, `[couple_back]`, `[couple_front_open_for_sound]` | Partial | Type-1 rear sections are automatically spawned for player buses, placed from authored anchors, synchronized in physics, rendered from their ODE pose, and removed/recreated with the lead bus. Scheduled map AI buses also load and render a paired type-1 rear section whose placement follows route bends from the coupling anchors and mirrors basic movement/signaling variables. AI sections remain kinematic and do not use ODE articulation; collision sweeps, spawn clearance, following headway, and junction occupancy now account for the rear footprint, and junction claims persist until the trailer clears. The player rear has no independent drive or steering; its physics braking and suspension consume its own section's script variables. When the rear config has `[couple_front_open_for_sound]`, its sound bank follows the player's interior/exterior viewpoint. Separate listener simulation and native gain/timing parity remain unverified. Alpha/yaw and beta/pitch axis mapping is an OpenBus interpretation; native parity is unverified. Numeric type-0 truck character records are retained even when beta endpoints descend, with an unsupported warning; type-0 truck joints remain absent. An empty `[couple_back]` path with `false` is treated as disabled with a warning. Installed AEG comments label the nonempty flag `reverse`, but the installed `.bus` scan found no `true` records, so reverse-orientation behavior remains unimplemented and unverified. |
| `[control_cable_front]`, `[control_cable_back]` | Partial | Matching active cables transfer between uniquely referenced, already-loaded vehicles, including a spawned player rear section. Each endpoint's coupling-variable gate is active above `0.5`, matching the installed AEG example's comment; a probe covers `0.75` and the inactive `0.5` boundary. Rear physics consumes its section's axle-brake and spring-factor script outputs; no direct cable-to-axle mapping is implemented. |
| `[sound_ai]` | Partial | AI vehicle initialization selects the authored AI sound bank and falls back to `[sound]` when absent. AI ambient/spatial playback parity remains unverified. See [audio status](IMPLEMENTATION_STATUS_AUDIO.md). |
| `[registration_automatic]`, `[registration_free]`, `[kmcounter_init]` | Partial | Registration selection/number seeding exist. `[registration_automatic]` accepts both a presence-only form and an optional explicit prefix. `OPENBUS_ODOMETER_MODE` selects `global` (default, shared across all models), `vehicle` (raw distance per `.bus` path), or `vehicle-default` (per-model raw distance plus `[kmcounter_init]`). Raw counters start at zero; fleet numbers and registrations do not affect them. Version-3 persistence keeps global and model counters separately; version-2 mileage is retained, while version-1 identity-based counters reset on migration. Full OMSI selection UI parity remains incomplete. |

The native `[ai_brakeperformance]` record provides five floating-point values,
defaulting to `1.6`, `0.6`, `0.3`, `0.2`, and `0.0`. OpenBus retains authored
values and those defaults in vehicle metadata, but does not apply them to AI
behavior. Static tracing shows that the first three feed a conditional AI
calculation, with an alternate path using only the first; the remaining two
enter separate state-update paths. Their units, precise behavioral meanings,
and quantitative impact are not established, so this finding does not define
a safe equivalence or tuning rule. `[ai_veh_type]` is likewise range-checked
and retained, but its category-dependent behavior is not implemented.

Other BUS gaps include the complete configurable input map and vehicle-family-specific view systems. The player runtime currently dispatches physical W/A/S/D transitions to scripts rather than implementing every OMSI input-context record.

The native OSC backend is selected by default and fails closed on compilation
errors; it does not silently switch to Lua. Set `OPENBUS_SCRIPT_BACKEND=lua` to
explicitly select the Lua backend. The native compiler treats the installed
`$++` compatibility token as a string no-op. Both script backends preserve the
float-stack condition across `{if}` / `{else}` branches and macro calls. This is required by
the DL05 front-door interlock: the door macro combines the caller's retained
condition with the ramp interlock. The `bus_20h-switch` control enables the stop
brake, not the separate parking brake; normal electrical, speed, and ramp
interlocks still apply.

Script-written `axle_brakeforce_<axle>_<side>` values are preserved as physics
commands; measured per-wheel force is published separately as
`axle_brakeforce_actual_<axle>_<side>` so render/physics update timing cannot
overwrite a command before it is consumed.

## Bus model CFG

DirectX `.x` meshes (including the DL05 Atron AFR4) provide vehicle-axis bounds for
frustum culling and picking after their frame transforms are applied. Their UVs use
the same internal V convention as OBJ/O3D, avoiding an inverted texture in the
vehicle renderer while preserving scenery texture orientation.
Static `.x` material diffuse colour, alpha, texture, specular highlight, and emissive
colour are carried into vehicle and scenery shading. Exact native lighting parity is
not verified.
Vehicle compressed DDS uploads limit mipmap sampling to the levels actually supplied,
including partial chains used by BRT Berlin traffic and vehicle texture arrays.

Auxiliary material maps can reference live script textures with `\S:<slot>`
(including the DL05 VDV and Atron transparency masks), rather than treating
those references as disk filenames. Both script backends allow drawing between
`STLock` and `STUnlock`, retain RGBA channel order for rectangles, and implement
`GetFontIndex`, `TextLength`, and `STTextOut` using the installed OFT bitmap fonts.
`STTextOut`'s Full Colour argument selects font colours; zero uses `STSetColor`,
not a transparent packed colour. `TextLength` shares drawing's authored glyph
fallback for lowercase-to-uppercase lookup, and drawing and measurement decode
UTF-8 codepoints consistently, resolving Latin-1 glyphs and falling back once
for unsupported codepoints. For multiline text it reports the widest line;
native `TextLength` parity remains unverified. Font/layout parity beyond this
subset remains unverified.
Font-directory indexes refresh when directory timestamps change, including
after definitions are added or removed, and cached OFT entries detect
file metadata changes even when the directory timestamp is unchanged. Runtime
font caches recheck OFT definitions and referenced color/alpha bitmaps by
timestamp and size when text is refreshed or a script font is used. Same-size
edits with unchanged file timestamps may still be missed.

Vehicle `[matl_nightmap]` layers normally fade in with darkness (`nightlighta` /
`envir_brightness`). Nightmaps on script-selected material items, and on meshes gated
by `[visible]`, are drawn at full strength in daylight, because their visibility
variable is the switch. This lets the DL05 `LM_*` warning lamps (`panel_LM` nightmap)
light up when their variables become active.

The DL05 window panes are authored double-sided, and OpenBus draws the same glass
layers OMSI does. Measured from the driver seat, the glass reduces scene brightness
by only about 12–21%. From outside, the windows look dark mainly because the interior
behind them uses a fixed ambient level, not because of the glass. No glass-specific
override is applied.

| Keyword / family | Status | Current boundary |
| --- | --- | --- |
| `[matl_bumpmap]`, `[matl_envmap]`, `[matl_freetex]`, `[matl_lightmap]`, `[matl_nightmap]` | Partial | Loading/shader/material paths exist, but controller, blending, binding, or visual-parity details remain incomplete. Environment-map behavior still needs representative visual validation. |
| `[matl_transmap]` with `[matl_alpha]` mode `2` | Active subset | Transmap alpha sampling and mode-2 depth writes are active; `[matl_noZwrite]` suppresses writes. Empty records warn and apply no map. Representative OMSI visual parity remains unverified. |
| `[matl_item]` | Partial | Item material states are selected from their controller through the vehicle runtime, including supported auxiliary material properties. Standalone items warn and subsequent supported modifiers apply to the base material; native behavior is unverified. Independent texture replacement and full native item scope are not implemented. |
| `[CTC]`, `[CTCTexture]` | Partial | `[CTC]` accepts the common two-value template-name/texture-directory form and an optional non-negative integer mode flag; `[CTCTexture]` maps named slots to default filenames. Startup appearance selection maps CTI slots through those filenames to base mesh textures; a matching `[friendlyname]` default paint uses its CTI item when available. CTI `[setvar]` values are applied before script initialization. CTI discovery is scoped to declared `[CTC]` template texture directories when they contain CTI files, falling back to broad discovery otherwise. Mode-flag semantics and representative asset parity remain unverified; template/mapping metadata is serialized in model-config JSON. |
| `[texchanges]`, `[newtexchangemaster]`, `[entries]` | Partial | Variable-length payloads are retained in source order and serialized in model-config JSON. `[entries]` validates its non-negative count against nonblank payload lines; counts for the other records and replacement selection remain unimplemented. |
| `[rendertype]` | Not supported for BUS models | The loader currently restricts this keyword to scenery-object configuration; BUS/vehicle model contexts are diagnosed as invalid. Scenery support is tracked in [scenery status](IMPLEMENTATION_STATUS_SCENERY.md). |
| `[fixed]` | Active subset | Suppresses inheritance of an `[animparent]` transform while retaining the part's own animations. OMSI parity for other `[fixed]` effects remains unverified. |
| `[absheight]` | Partial | Scenery height placement is active; broader model-family transform semantics are not implemented. |
| `[light_enh]`, `[light_enh_2]`, `[spotlight]` | Partial | `[light_enh]` / `[light_enh_2]` render base alpha-masked billboards with controller brightness, smoothing, direction modes, and cone attenuation; fog and effect flags remain incomplete. `[spotlight]` retains twelve parameters and renders approximate script-selected beams; native beam, attenuation, and shadow parity remain unverified. Basic `[illumination_interior]` / `[interiorlight]` point-light shading includes distance attenuation; a GPU probe covers color isolation, zero strength, and near/far attenuation, but OMSI intensity parity is unverified. |
| `[smoke]` | Partial | Nineteen authored fields are retained and serialized; no exhaust/particle system is created. |
| `[VFDmaxmin]` | Partial | Six finite values and the optional context flag are retained; an installed E400 labels the record as a visibility bounding box, but coordinate ordering and view-context behavior are not verified or implemented. |
| `[tex_detail_factor]` | Partial | Positive finite scalar is retained, serialized, propagated to Diligent vehicle materials, and applied as `log2(factor)` mip LOD bias; native texture-switch parity and the non-Diligent path are unverified. |
| `[terrainmapping]` | Partial | Variable-length payloads are retained verbatim and serialized in model-config JSON; terrain/material rendering is not implemented. |
| `[origin_from_mesh]` | Partial | Source transform metadata supplies the pivot when available; otherwise the parsed mesh bounds center is used. Native pivot parity remains unverified. |
| `[texttexture]`, `[texttexture_enh]` | Partial | Dynamic surfaces, alignment modes 0–5, font-height/visible-pixel vertical alignment, center/right OFT alignment accounting for inter-glyph spacing, uppercase retry for missing lowercase OFT glyphs with matching `TextLength` lookup, widest-line `TextLength` for `@`/newline-separated strings, UTF-8 codepoint decoding in authored-font drawing and measurement, Latin-1 glyph lookup and single fallback for unsupported codepoints, question-mark/first-defined fallback for other missing OFT glyphs, Latin-1-range UTF-8 OFT glyph identifiers, UTF-8/degree/`@`/lowercase/common ASCII and typographic punctuation/selected-accented-Latin-1/German-umlaut/`ß`/selected-currency/legal/mathematical-symbol/directional-arrow/punctuation-dot/common-Unicode-space/selected-Greek-letter/micro-sign handling in the 5x7 fallback, and OFT/bitmap reload on text refresh or script-font use are active. Exact native spacing-aware alignment and `TextLength` parity, other missing-glyph behavior, and broader fallback glyph coverage remain unverified/incomplete; same-size asset edits with unchanged timestamps may be missed. |
| `[illumination_interior]`, `[interiorlight]` | Partial | Controller-driven point-light shading, mesh assignments, and distance attenuation are active. GPU coverage exercises color, zero strength, and attenuation; controller integration with representative assets and OMSI intensity parity remain unverified. |
| `[mouseevent]` | Partial | Transformed-triangle picking, captured press/held-drag/release, and player W/A/S/D event transitions are active. Handler lookup and dispatch normalize authored punctuation consistently (including DL05 `bus_20h-switch`); drag/release handlers are optional. Configurable key maps and scenery-object mouse dispatch are not complete. |

## Passenger-cabin and path CFGs

`[drivpos]`, `[passpos]`, `[entry]`, `[exit]`, basic `[pathpnt]` / `[pathlink]`, `[stepsoundpack]`, and room-height transitions are loaded. Step-sound packs are selected per authored path link and played as spatial one-shot footsteps while passengers move; the 0.48-second cadence and round-robin sample choice are OpenBus approximations, not verified native behavior. Passenger seats now have a deterministic per-vehicle occupancy service. Scheduled AI buses stop at matched timetable calls; station-ID-only trips can use complete directed station-link routes. Nearby player buses also service mapped calls when stopped and aligned with the route. Scheduled waiting queues render independently of the ambient pedestrian cap; queue-to-door approaches search alternate nearby directed human paths when the nearest cannot reach the door, replan from the rider's current rendered pose after material door movement, and retain direct interpolation when no suitable path is available.

- Type-1 articulated buses share one passenger service across lead and trailer sections. Trailer seats participate in boarding and alighting; reciprocal `[linkToNextVeh]` / `[linkToPrevVeh]` cabin points connect section-local path graphs in both directions. Seated/moving passengers render in their owning section, seat/path-link script variables are section-local, and player passenger mass is applied to the owning section's physics simulation. This behavior is regression-tested, but native link-tag parity and live in-game validation remain unverified. `[noticketsale]` behavior is still incomplete. A passenger whose ticket is selected for stamping walks to the first configured `[stamper]`, pauses, and returns to the entry queue; hand/ticket animation and native stamping behavior remain absent.
- Waiting riders are assigned round-robin across service routes at a shared stop before their downstream destination is chosen, so a route with more destination options does not capture a disproportionate share of the queue. Only a matching bus serving that route and stop boards them. Before boarding, a nearby directed human spline supplies a world destination where available, otherwise the mapped stop is used. After alighting, a rider follows the assigned or alternate directed pedestrian route only when a 0.5 m connector, height match, and curb-side check pass; otherwise the rider disappears. Road safety and visual behavior remain unverified. Passengers follow connected cabin path links where available, with a direct fallback; seated humans are rendered. Authored `.hum` passenger mass contributes to player-bus total mass and combined center of gravity at occupied seat positions; human inertia and in-game physics parity remain unverified.
- `PAX_Entry#_Req` and `PAX_Exit#_Req` target the assigned door. Boarding uses the first entry; alighting selects a reachable exit for each seat, or the nearest known exit when no route connects. The runtime manages slots 0–7; higher script-defined indices are not managed. Boarding waits for the entry to open. An alighter can approach a connected exit while it is closed, but cannot pass it until open; without a connected path they wait seated. Alternate boarding entries, simultaneous movement, and native door-choice parity remain unimplemented.
- Matching waiting riders request entry only if seating is free or an alighter will free a seat. A reserved boarder keeps the request until boarding finishes; riders for other services and full buses do not request entry.
- `GetHumanCountOnPathLink` reports the active cabin-path passenger from simulation, independent of whether the bus is rendered. Direct fallback paths and scenery/world paths do not produce cabin-link occupancy.
- Scheduled AI buses set `AI_Scheduled_AtStation` to 1 on stop arrival and -1 after passenger service; they hold position until the vehicle script clears it to 0.
- `int_haltewunsch` fires within 200 m of the generated pedestrian destination, or the originally assigned mapped-stop position if no destination was found. Normal destination-based alighting checks the configured exit position on arrival, including for repeated stop IDs, and rechecks player-bus drift. Forced terminal or cancelled-service unloading can override the check. Requests are rearmed after intermediate stops. Native request timing remains unverified.
- The on-foot panel selects a line, ordered `.ttl` course/trip, and first stop for player passenger service. Service follows the selected route, progresses in course order at its terminus, and stops at course end or when requested after the current trip. "Drive as an additional bus" leaves AI service running. Otherwise active AI buses on the same trip route unload everyone at their next mapped stop, do not board passengers, and proceed without further stops to the mapped terminus; if none is active, one pending AI departure on that route is skipped. Matching does not depend on departure time or profile, and therefore cannot distinguish courses sharing the same trip route. Parser, course progression, takeover-policy lifecycle, and passenger-retirement probes exist. A BRT Berlin UI smoke test covered selection, additional-bus mode, spawning, and requesting a stop; actually driving to the terminus remains unverified end to end.
- Map ticket-pack and currency records populate `getticketname`, `getticketvalue`, and `givechangecoin` for player and AI vehicles. Ticket-pack age/station eligibility and purchase/stamping probabilities gate a simulated ticket transaction; a passenger can walk to the first configured ticket machine and to configured money/change points, waits for driver `GiveChangeCoin` calls to cover modeled change, and walks to the first configured stamper when stamping is selected. Dispensed coins trigger short-lived generic coin visuals at the configured change point, falling back to the money point or ticket machine; configured coin models and sound are not yet used. Physical money transfer, ticket-selling UI, hand/ticket animation, native coin dispensing behavior, and live visual validation remain incomplete.
- Legacy `[ticket_sale_money_point]` and `[ticket_sale_change_point]` read exactly five finite numbers: xyz position, then signed x/y coordinate variation. These feed the same passenger movement and generic coin-position paths as the `_2` records; only `_2` reads an optional animation-parent identifier. Later valid records win in source order, including when the forms are mixed; malformed records preserve the last valid point. Variations and animated parents remain retained only. Installed `Vehicles/MAN_SD202/Model/passengercabin_D92.cfg`, `Vehicles/MAN_SD200/Model/passengercabin.cfg`, `Vehicles/Dennis_Enviro400/model/passengercabin.cfg`, and `Vehicles/HH109_Stadtbus_VHHPVG_AI/Model/passengercabin_solo_atron.cfg` provide five-value records and field comments (`pos_x/y/z`, `var_x/y`); `Vehicles/London Citybus 400/model/passengercabin_Dual-Door.cfg` demonstrates the `_2` parent. This is asset-based evidence; live OMSI payment/hand-animation parity is unverified. Online [model-format documentation](https://openomsi.org/docs/formats/models-cfg-and-o3d/) did not establish the cabin record layout, so it was not used to infer legacy aliases.
- Extended path fields and actual step-sound playback/route use remain incomplete.
- HOF, stop-announcement, and arrival-board integration remains absent. Scheduled AI bus scripts receive timetable stop names, profile-selected arrival/departure times, and route-based delay; `GetTTTerminusIndex` returns the zero-based index of the last mapped stop on the bus route, or `-1` when no stops are mapped.

## Evidence and related pages

Implementation references: [VehicleConfigLoader.cpp](../src/config/VehicleConfigLoader.cpp), [ModelConfigLoader.cpp](../src/config/ModelConfigLoader.cpp), [BusSimulation.cpp](../src/physics/BusSimulation.cpp), and [RenderLoop.cpp](../src/app/runtime/RenderLoop.cpp). Regression coverage includes [VehicleConfigProbe.cpp](../tests/VehicleConfigProbe.cpp), [ModelConfigProbe.cpp](../tests/ModelConfigProbe.cpp), and [ViewpointProbe.cpp](../tests/ViewpointProbe.cpp). The layout reference is [OMSI_BUS_FORMAT_REFERENCE.md](OMSI_BUS_FORMAT_REFERENCE.md); this status is also summarized in the [configuration status index](CONFIGURATION_IMPLEMENTATION_STATUS.md).
