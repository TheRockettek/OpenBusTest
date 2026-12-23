# OMSI `.cfg` general configuration reference

This reference is inferred from the CFG files supplied with the OMSI examples.
The corpus contains several independent configuration languages that all use
the same keyword-oriented syntax. A CFG file must be interpreted according to
its role; a `[mesh]` in a vehicle model CFG does not have the same surrounding
context as `[mesh]` in an environment or object CFG.

The files should not be physically moved without rewriting references. BUS,
model, path, sound, and passenger-cabin files contain relative paths to one
another. The classifications below are therefore logical configuration types.

## 1. Shared syntax

CFG files use the same rules as the BUS files:

- A keyword must be the only content on its line and start at column zero.
- Values are read from following lines until the block's fixed layout, count,
  or terminator has been consumed.
- Unknown/non-keyword text is normally ignored while searching.
- Repeated keywords create ordered records.
- Some blocks use a count followed by that many records.
- Some blocks use `[end]` or a family-specific terminator.

See [OMSI_BUS_FORMAT_REFERENCE.md](C:/Users/blane/Desktop/OpenBusTest/Docs/OMSI_BUS_FORMAT_REFERENCE.md)
for the common parser rules and commenting conventions.

## 2. Vehicle/model CFGs

These are the large model files referenced by a BUS `[model]` section.

### `[mesh]`

Adds one `.o3d` mesh filename. Repeated `[mesh]` blocks add meshes in order.
The order is significant for later script, texture, animation, and collision
references.

### `[LOD]`

One LOD threshold or distance value. Multiple LOD records may select different
model detail levels.

### `[rendertype]`

One render classification. For scenery-object files and scenery model CFGs,
OpenBus recognizes numeric values and the named categories `presurface`,
`surface`, and `on_surface`, routing them through corresponding render passes.
An explicit scenery model-part value takes precedence over the SCO-level value;
otherwise the SCO value is used. This precedence and complete native OMSI
render-order behavior remain unverified. BUS/vehicle model CFG contexts are
currently diagnosed as invalid by the loader.

### `[fixed]`

On bus-model meshes, marks following geometry as fixed relative to its
`[animparent]`. OpenBus retains the marker and does not inherit that parent's
animation transform for the part; its own animations remain active. Other OMSI
effects of this marker have not been verified.

### `[absheight]`

Marks height handling as absolute/world-referenced. The following layout is
model-family-specific.

### `[collision_mesh]`

One collision mesh filename, normally an `.o3d`. In OpenBus model CFGs the
record is associated with the current `[mesh]` when one exists; otherwise it
is a model-level collision mesh. Resolved mesh triangles are used for the bus
chassis collider. Parts marked `[nocollision]` or `[isshadow]` do not contribute
their associated collision mesh. If no usable collision mesh remains, the
configured collision box is used instead.

### `[viewpoint]`

Restricts mesh visibility with a bit mask:

- `1`: player-vehicle exterior
- `2`: player-vehicle interior
- `4`: non-player vehicle

Add flags to enable multiple categories; `0` means all viewpoints.

### `[mouseevent]`

Starts a mouse-interaction record. The following lines identify the clickable
mesh/event and its script or variable action; the exact record is model
specific.

### `[illumination_interior]`

A repeated assignment of four zero-based indexes into the model-wide ordered
`[interiorlight]` records. Use `-1` for an unused slot. The keyword must follow
`[mesh]`.

### `[boundingbox]`

Defines a cuboid collider using size x/y/z followed by center x/y/z, in metres
relative to the model origin. For bus models, these dimensions override the
BUS-file `[boundingbox]` for chassis collision and mass construction; absent a
model-level record, the BUS box remains the fallback.

### `[nocollision]`

Disables collision contribution from the current mesh. It does not hide the
mesh or alter its render material. If every declared collision mesh is excluded,
OpenBus falls back to the configured box rather than leaving the bus without a
chassis collider.

### `[isshadow]`

Marks the current mesh as a fake shadow. OpenBus keeps the authored mesh and
material, draws it through the transparent pass, and projects it onto the
ground plane so chassis bounce and body roll do not lift or tilt the shadow.

### Scenery-object CFGs (`.sco`) in the map runtime

Do not assume the bus-model behavior above applies automatically to map
scenery. Grande Porto `.sco` examples commonly declare `[mesh]` directly; tree
objects may also have `[tree]` texture/size data and an editor-only helper
mesh. OpenBus renders supported O3D and static text, binary, and MSZIP-compressed
DirectX `.x` meshes, selects configured nonzero LODs using its vehicle distance
mapping, and uses crossed textured planes for `[tree]` previews. Full OMSI LOD
parity, animated/skinned X content, scenery scripts, and scenery mouse events
remain incomplete.

Map collision construction prefers supported O3D/X geometry referenced by
SCO/model `[collision_mesh]` records for ordinary tile `[object]` placements.
When no usable collision mesh is available, `[boundingbox]` supplies a box
collider; if neither is available, first-LOD O3D/X model geometry is used.
`[nocollision]` excludes the object unless its SCO also declares `[surface]`,
which enables tyre collision. Collision triangles are spatially indexed and
clipped into every map tile overlapped by the transformed mesh, so long bridges
and custom junction models remain collidable while tiles stream in and out.
Collision for attached or spline-attached scenery and unsupported collision
mesh formats remains incomplete. Road-profile spline collision is a separate
path from scenery-object collision and from the bus chassis collider.
Ordinary map objects receive a bilinearly sampled terrain height plus their
authored vertical placement value unless the SCO/model declares `[absheight]`;
those placements use the authored vertical coordinate as an absolute world
height and do not add terrain elevation.

## Camera keywords

### `[add_camera_driver]` and `[add_camera_pax]`

Define driver or passenger cameras using local position, orbit distance, field
of view, initial pan, and initial tilt. Pan is positive right and tilt is
positive up.

### `[add_camera_reflexion]` and `[add_camera_reflexion_2]`

Define reflection cameras. Reflection textures use zero-based names such as
`reflexion0.bmp`. The second form adds a culling value that stops rendering
when the mirror leaves the view. Their direction follows the player's camera
position like a planar mirror.

### `[add_camera_reflexion_static]` and `[add_camera_reflexion_2_static]`

OpenBus extension: fixed-direction variants of the reflection cameras above
that ignore the player's camera position.

### `[set_camera_std]`

Sets the zero-based default driver-camera index.

### `[set_camera_outside_center]`

Sets the local point around which the exterior camera rotates.

### `[CTC]`

Starts a colour/texture-change configuration. The common values are a
scheme/name, a texture directory or source, and a mode/flag.

### `[CTCTexture]`

Maps one CTC texture variable/name to one texture filename. Repeated records
define the complete paint-scheme texture set.

### `[newtexchangemaster]`

Starts a texture-change master. Common leading values are a base texture
filename and a replacement/variable name, followed by an `[entries]` list.

### `[entries]`

Count-prefixed entries associated with the preceding texture-change master:

```text
[entries]
<count>
<entry filename or value 1>
...
```

### `[scripttexture]`

Defines a dynamic script-driven texture surface. Common leading values are
width and height in pixels, followed by script texture options. Repeated
blocks define displays such as LED/VFD signs. Drawing is clipped to the fixed
surface dimensions; out-of-bounds pixels do not resize or shift the canvas.

### `[texttexture]`

Defines a named text-rendering surface. The runtime creates a transparent
texture and writes the variable's text using the internal font name. Basic
text textures are horizontally center-aligned. Common values include:

1. Texture identifier
2. Font identifier or font family
3. Width in pixels
4. Height in pixels
5. Font-colour mode (`0` uses the configured RGB colour; `1` uses the font's
  colour image)
6. RGB colour channels (0–255)

Exact trailing values vary by model version.

When no OFT font is available, OpenBus uses a built-in 5x7 fallback. It treats
valid UTF-8 sequences as one glyph, draws the degree sign, and interprets `@`
as a line break. Lowercase shapes and common ASCII punctuation are included;
unsupported fallback glyphs render as `?`.

### `[texttexture_enh]`

Enhanced text texture definition. The examples commonly contain a texture
name, font name/size/style, dimensions, colour channels, and alignment/format
flags.

The font-colour mode has the same meaning as in `[texttexture]`. Horizontal
alignment values `0`, `1`, and `2` mean center, left, and right. Values `3`–`5`
are spacing-aware centering modes. OpenBus centers modes `3`–`5` using font
advances and resolves odd-pixel ties toward the left for `4` and right for `5`;
native parity for these spacing-aware modes remains unverified. The final grid field is a `0`/`1`
vertical pixel-alignment mode, not extra horizontal glyph spacing: `0` centers
using the font line height, while `1` centers using the visible glyph-pixel
bounds. In OpenBus, text surfaces are refreshed after scripts run when their
source string changes; a nonzero local `Refresh_Strings` request also triggers
a check and is consumed after the script pass. This covers installed scripts
that update a configured text string without setting the request. Native
refresh timing has not been independently verified.

### `[VFDmaxmin]`

Six finite values and an optional view-context flag. An installed E400 labels
the record as a visibility bounding box; coordinate ordering and view-context
behavior remain unverified. OpenBus retains the values without applying them.

### `[tex_detail_factor]`

One positive finite detail-texture strength/scaling factor. Diligent vehicle
material sampling uses `log2(factor)` as an approximate mip LOD bias; native
texture switching and other render paths remain unverified.

### `[terrainmapping]`

Terrain/material mapping data for a model surface. Layout varies considerably;
it can contain a texture or mapping descriptor rather than a simple numeric
record. OpenBus retains the payload lines verbatim in model-config JSON;
terrain/material rendering is not implemented.

## 3. Surface and texture CFGs

These are commonly named after an image, for example
`2_strasse2.bmp.cfg`, and describe how a texture behaves as a road or terrain
surface.

### `[puddles]`

Enables puddle/wetness behaviour for the texture. It is commonly a marker with
no value lines.

### `[moisture]`

Enables moisture behaviour for the texture. It is commonly a marker with no
value lines.

### `[surface]`

One integer surface type:

| Value | Surface |
| ---: | --- |
| 0 | Asphalt (default) |
| 1 | Concrete |
| 2 | Cobblestone |
| 3 | Dirt |
| 4 | Grass |
| 5 | Gravel |
| 6 | Snow |
| 7 | Deep snow |

The supplied `2_strasse2.bmp.cfg` uses:

```text
[puddles]

[moisture]

[surface]
0
```

This means the texture supports puddle/moisture effects and is classified as
asphalt.

### `[NightMapMode]`

Selects how a night texture/map is applied. The mode values are renderer
version dependent.

### `[scripttexture]`

Also occurs in model CFGs and describes a dynamic texture surface. When used
in a standalone texture/material context, interpret its dimensions and
following options as texture metadata rather than a mesh declaration.

## 4. Passenger-cabin CFGs

These files are referenced by BUS `[passengercabin]`.

### `[drivpos]`

Five values describing a driver position:

1. Local x
2. Local y
3. Local z
4. Camera/pivot distance
5. Driver/view flag

### `[passpos]`

Five values describing one passenger standing/seated position:

1. Local x
2. Local y
3. Local z
4. passenger/camera radius or interaction value
5. passenger/view flag

Repeated blocks create passenger positions.

### `[entry]`

One passenger entry-point or door/boarding index. Repeated blocks define
multiple entries.

### `[exit]`

One passenger exit-point or door/alighting index. Repeated blocks define
multiple exits.

### `[linkToNextVeh]` and `[linkToPrevVeh]`

One passenger-cabin connection index for an articulated or coupled vehicle.
The value links this cabin to the next or previous vehicle section.

### `[stamper]`

Defines a ticket-stamping or passenger interaction point. The common record
contains an index and local transform values.

### `[illumination_interior]`

Assigns up to four model-wide interior-light indexes to the current mesh; `-1`
marks an unused slot. See the bus-model reference for the `[interiorlight]`
record fields.

## 5. Path CFGs

These are referenced by BUS `[paths]`.

### `[pathpnt]`

Three local coordinates for a passenger path point:

1. x
2. y
3. z

Repeated points form walking/boarding paths. Additional values may follow for
direction, width, or path flags in newer files.

### `[stepsoundpack]`

Count-prefixed list of step-sound filenames:

```text
[stepsoundpack]
<count>
<sound 1>
...
<sound count>
```

Repeated blocks can assign different sound packs to different floors or path
regions.

`[next_stepsound]` selects the pack used by subsequent passenger path links.
OpenBus plays one-shot samples from that pack while passengers walk; cadence and
sample order are approximations, not verified native behavior.

## 6. Sound CFGs

### `[loopsound]`

Defines one looping sound. The common record contains:

1. Sound filename
2. Sample rate
3. Control variable, often `velocity`
4. Maximum/control range
5. Loop or mode flag

### `[3d]`

Defines 3D sound placement or attenuation parameters. The common values begin
with local coordinates and are followed by sound-distance or direction data.
Exact record length is sound-file specific.

## 7. AI, traffic, and network CFGs

### `[ailist]`

Defines an AI vehicle list. The common opening values identify a list/type and
count, followed by vehicle BUS filenames. Preserve vehicle order and all
weights/quotas following filenames.

### `[aigroup_2]`

Defines a named AI group and its weighted vehicle entries. A typical entry is:

```text
vehicles\SomeVehicle.bus    <weight>
```

### `[aigroup_depot]`

Defines a depot/group name and its associated operator or location. It is
usually followed by depot-specific vehicle and paint/registration records.

### `[busstop]`

Defines one bus stop. The common record begins with a stop name, station/index
identifiers, position or radius values, and flags. Repeated records create the
stop database.

### `[signalroute]`

Starts a traffic-signal route record. It is followed by signal identifiers and
entry/connection data.

### `[StnLink]`

Defines a station/link connection. The common values include distance or
timing, station identifiers, local offsets, and link/flag values. Preserve
the complete record because the layout is map-family-specific.

## 8. Environment and world CFGs

### `[sky_textures]`

List of sky texture filenames, normally one per line. Order maps to the
environment's sky/time-of-day stages.

OpenBus uses the three root `envir.cfg` entries for the sky backdrop, blending
night to twilight below zero sun altitude and twilight to day above zero using
`[twilight_start_end]`. This is an explicit approximation; exact native
texture selection and interpolation have not been established. If the root
configuration is unavailable or invalid, OpenBus tries the first map-local
entry as a static fallback. Additional map-local entries are retained but are
not selected. Unresolvable or undecodable images are logged and leave the
procedural clear color in use.

When available, `helper/skybox.x` is parsed and rendered with its authored
geometry and UVs. If it is missing or cannot be loaded, the renderer uses a
screen-space fallback. That fallback maps the texture's upper hemisphere from
its zenith at the top edge to the horizon at the bottom edge; rays below the
horizon sample the horizon edge. This matches the upper-hemisphere layout of
the installed `himmel*.bmp` sky textures rather than treating them as
full-sphere panoramas. The backdrop is not injected into reflection views.

### `[cloudtype]`

Four common values:

1. Cloud type name
2. Cloud texture filename
3. Distance/scale
4. Cloud classification

Repeated blocks define the available cloud types.

### `[startdate]`

One date in `YYYYMMDD` form used as the environment/calendar start date.

### `[currency]`

Defines currency name and a mode/precision flag, followed by repeated `[coin]`
records.

### `[coin]`

Two values:

1. Coin mesh filename
2. Coin denomination

## 9. Controls and game configuration

### `[game]`

Marker for game-level keyboard/controller bindings. It is commonly followed by
repeated `[entry]` blocks.

### `[ctrl]`

Defines one controller device. The common values are device name and an
enable/type flag.

### `[axis]`

Defines one controller axis mapping. The common record includes device/axis
indices, inversion, scale, dead zone, and range values.

### `[entry]`

In keyboard/game CFGs, `[entry]` defines an action binding rather than a
passenger-cabin entry. The common values are action name, key/button code, and
modifier or mode flags. Interpret it according to the containing CFG type.

## 10. Global and metadata CFGs

### `[friendlyname]`

One display name for the configuration.

### `[description] ... [end]`

Free-form description terminated by `[end]`.

### `[usrinfo]`

Installation/user metadata. This may contain serial numbers, usernames, local
installation paths, or other sensitive values. Do not copy it into source
control or new documentation; redact it when sharing diagnostics.

## 11. Recommended logical organization

Do not move the supplied files in place without updating every relative
reference. For a new bus project, use a logical layout such as:

```text
vehicle/
  bus/
    citybus.bus
  model/
    citybus.cfg
    meshes/
    textures/
    collision/
  passenger/
    citybus_passengercabin.cfg
  paths/
    citybus_paths.cfg
  sound/
    citybus_sound.cfg
  scripts/
    *.osc
    *.txt
  surfaces/
    asphalt.bmp.cfg
    wet_road.dds.cfg
  environment/
    sky.cfg
    clouds.cfg
  ai/
    ailist.cfg
    depots.cfg
  controls/
    keyboard.cfg
```

The existing corpus can be classified without moving it:

- Large CFGs containing `[mesh]`, `[CTC]`, `[LOD]`, and texture sections:
  **model CFGs**.
- Image-named CFGs containing `[surface]`, `[moisture]`, or `[puddles]`:
  **surface/material CFGs**.
- Files containing `[drivpos]`, `[passpos]`, `[entry]`, and `[exit]`:
  **passenger-cabin CFGs**.
- Files containing `[pathpnt]` or `[stepsoundpack]`: **path CFGs**.
- Files containing `[loopsound]`: **sound CFGs**.
- Files containing `[ailist]`, `[aigroup_*]`, `[busstop]`, `[signalroute]`,
  or `[StnLink]`: **AI/network CFGs**.
- Files containing `[sky_textures]`, `[cloudtype]`, or `[startdate]`:
  **environment CFGs**.

## 12. Conversion checklist

1. Identify the containing configuration type before interpreting a keyword.
2. Preserve relative paths and filename case.
3. Keep repeated records in their original order.
4. Validate count-prefixed blocks after adding or removing entries.
5. Keep mesh, collision mesh, texture, CTC, and script indices synchronized.
6. Keep passenger entries/exits aligned with the cabin and door scripts.
7. Keep path points ordered and continuous.
8. Keep surface classification files beside, or referenced relative to, the
   textures they describe.
9. Exclude `[usrinfo]` values from commits and shared diagnostics.
10. Add one configuration family at a time and test the vehicle after each
    family is connected.
