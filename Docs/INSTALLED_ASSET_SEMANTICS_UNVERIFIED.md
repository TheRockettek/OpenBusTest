# Installed asset semantics requiring verification

These installed asset records trigger parser or runtime findings, but their
intended OMSI semantics are not established well enough to safely relax
validation or invent fallback values. Keep each finding open until supported
by authoritative format evidence or a native OMSI comparison.

## `[crashmode_pole]` with zero values

- Installed example: `Sceneryobjects\Berlin-300 Objekte\Extern\BHD\Details\kasten_az_offen.sco`
- The record at line 25 contains `0` for resistance and `0` for break angle.
- The current parser requires both values to be finite and greater than zero.
- A one-file `OpenBusConfigAudit` run reports the record as invalid with
  `resistance and break angle must both be finite and greater than zero`.
- The public SCO format summary groups `[crashmode_pole]` with movable-object
  physics but does not define whether zero means disabled, invalid, or another
  mode: <https://openomsi.org/docs/formats/scenery-objects-sco/>.

Do not silently reinterpret zero as a default resistance or break angle. Verify
the native behavior and any related collision setting before changing the
parser or runtime.

## `[tree]` value ordering and ranges

- Installed example: `Sceneryobjects\Berlin-300 Objekte\Extern\BHD\Natur\Trees\gras_01.sco`
- The record at line 20 contains the texture `gras_01.dds`, followed by
  `2.5`, `2`, `2`, and `2`.
- The current parser interprets those four numbers as minimum height, maximum
  height, minimum ratio, and maximum ratio, then rejects the record because
  the maximum height is below the minimum height.
- A one-file `OpenBusConfigAudit` run reports
  `expected valid height and ratio ranges`; the completed full-installation
  audit reported 40 such findings before the latest parser rerun.

The field order and accepted ranges need authoritative format evidence or a
native comparison. Do not reorder values or broaden ranges based only on this
single asset.

## Negative O3D specular color in a static taxi

- Installed example: `Sceneryobjects\Berlin-300 Objekte\Extern\BHD\Details\Statische_Fahrzeuge\Taxi_3.sco`
  references `model\Taxi3.o3d`.
- The SCO passes `OpenBusConfigAudit`, but a Berlin-300 HTTP runtime attempt
  fails while drawing `Taxi3.o3d`: material 0, specular channel 0 is `-1`.
  The new diagnostic reports the model path and material index.
- Disabling map AI and human traffic does not change the failure. The same
  `MAN_DL05` player bus on BRT Berlin reaches `capture_ready` and completes a
  view capture, narrowing this failure to Berlin-300 scenery rather than that
  player bus.
- The O3D decoder retains the authored specular floats. Available format
  references do not establish whether `-1` is an intentional sentinel for
  disabled specular or invalid material data.

Do not clamp this value or relax the renderer's material validation until the
O3D convention is established with authoritative format evidence or native
OMSI comparison. The Berlin-300 release gate remains open.

## E400 passenger-cabin ticket-point records

- Installed example: `Vehicles\Dennis_Enviro400\model\passengercabin.cfg`,
  with `[ticket_sale_money_point]` at line 105 and
  `[ticket_sale_change_point]` at line 112.
- The E400 bus configuration audits as valid, but the audit reports both
  unsuffixed passenger-cabin records as unhandled/unknown.
- OpenBus currently parses the suffixed `_2` forms, retaining three position
  values, two coordinate variations, and an optional animation-parent name.
  The checked-in native keyword catalog confirms dispatch entries for the
  unsuffixed names but does not recover their payload layout or consumer.

Do not alias these records to the `_2` parser until their native field layout
and runtime behavior are established.

## E400 model `[viewpont]` records

- Installed example: `Vehicles\Dennis_Enviro400\model\model_E400_NWFB_LTE.cfg`,
  with `[viewpont]` at lines 3351 and 3370.
- `OpenBusConfigAudit` reports both as unknown model-config tags. The E400
  scenario nevertheless reached `capture_ready` and produced a capture, which
  does not establish that the records are safely ignorable.
- The spelling resembles a typo for another view-related keyword, but no
  authoritative mapping has been verified.

Do not normalize this spelling or infer camera behavior without checking the
source asset documentation or comparing the native runtime.

## `[matl_envmap_mask]` texture and reflection semantics

- The installed root contains 106 SCO and 307 CFG records across 165 files.
  Examples place one texture path after `[matl_envmap_mask]` in material
  configuration, often near `[matl_envmap]`.
- The checked-in native keyword catalog confirms dispatch to a shared material
  modifier helper, but does not recover the payload consumer or rendering
  behavior.
- The [openOMSI model-format reference](https://openomsi.org/docs/formats/models-cfg-and-o3d/)
  documents `[matl_envmap]` reflectivity but does not specify this mask. A
  [community discussion](https://reboot.omsi-webdisk.de/community/thread/1700-verwendung-matl-envmap-mask/)
  describes the texture as limiting where reflections appear and discusses
  alpha transparency, but does not establish whether the mask replaces or
  multiplies the authored envmap strength or which channel is sampled.
- OpenBus currently reports the tag as unknown and does not load or apply its
  texture. Do not ignore it or invent a channel/blend rule based on the name
  alone.

Verify the sampled channel, combination with `[matl_envmap]` strength and
diffuse alpha, missing-texture behavior, and whether the same behavior applies
to both vehicle model CFGs and scenery objects before implementing it.

## Scenery-object `[collision]` marker

- Installed example: `Sceneryobjects\# LPO\Verkehr\1 - Verkehrszeichen\Gefahrschilder\Z 301 - VORFAHRT\Va 1\Vorfahrt.sco`, with `[collision]` at line 20 after `[collision_mesh]` and `[fixed]`.
- `OpenBusConfigAudit` reports the SCO as valid with an unknown-keyword warning for `[collision]`. The focused Bad Karlstein `OpenBusMapAssetCheck` reports the marker in 802 parser-context findings across 401 distinct SCO sources.
- The available [SCO format reference](https://openomsi.org/docs/formats/scenery-objects-sco/) lists `[collision_mesh]` and `[nocollision]`, not `[collision]`. The [collision overview](https://reboot.omsi-webdisk.de/wiki/entry/66-collisions/) describes `[fixed]` as keeping scenery in its authored position after a player collision, but does not establish a meaning for `[collision]`.

Do not treat this marker as an alias for `[fixed]`, `[collision_mesh]`, or
`[nocollision]` without authoritative format evidence or a native comparison.

## Required follow-up

1. Establish each record's native meaning and valid boundaries.
2. Add representative regression fixtures for the verified interpretation,
   including boundary and disabled cases.
3. Rerun the affected asset audits and retain the release gate until the
   findings are resolved or explicitly waived.
