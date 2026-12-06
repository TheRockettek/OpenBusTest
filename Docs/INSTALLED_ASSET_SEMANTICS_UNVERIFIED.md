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

## Required follow-up

1. Establish each record's native meaning and valid boundaries.
2. Add representative regression fixtures for the verified interpretation,
   including boundary and disabled cases.
3. Rerun the affected asset audits and retain the release gate until the
   findings are resolved or explicitly waived.
