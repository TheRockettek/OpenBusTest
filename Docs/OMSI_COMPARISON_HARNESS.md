# OMSI/OpenBus comparison workflow

This is an operator-assisted capture workflow, not an automated native-parity
test. OMSI's `-windowed` flag selects window mode, but on the tested 5120x1440
desktop the game initially created a desktop-sized borderless window. The
launcher below starts OMSI minimized, waits for a fresh `logfile.txt` entry
confirming window mode, resizes the owned game window before showing it, then
checks the actual rectangle and maximized state. By default it refuses to send
keyboard or mouse input. Its opt-in map-loading mode uses the separately
verified OMSI start-dialog helper after the window bounds are confirmed.

An experimental local MCP sidecar can inspect OMSI SDK objects and read or
write process memory; its setup, risks, and current automation limitations are
documented in [OMSI_MCP_VALIDATION.md](./OMSI_MCP_VALIDATION.md).

## Launch OMSI in a bounded window

Run this in an interactive PowerShell terminal:

```powershell
$env:OPENBUS_OMSI_ROOT = 'C:\Program Files (x86)\Steam\steamapps\common\OMSI 2'
.\tools\OmsiWindowedValidation.ps1
```

By default, the script requests a 1280x800 window, capped at 75% of the current
display width and height. It restores the OMSI window only after a fresh
window-mode log entry and checks that the visible window is not maximized and
is smaller than 80% of the display in both dimensions. While the script waits,
click the bounded OMSI window and use the normal OMSI menus to select a map,
bus, HOF, date, and time. The script monitors the window bounds and minimizes
it if it leaves them.

To request an exact Windows client-area size instead of an outer-window size:

```powershell
.\tools\OmsiWindowedValidation.ps1 -ClientWidth 960 -ClientHeight 640
```

To request a map-only start at a named spawn location, supply both names and
explicitly opt in to possible persistent changes:

```powershell
.\tools\OmsiWindowedValidation.ps1 `
  -CaptureDirectory C:\OpenBusCaptures\grundorf `
  -ClientWidth 960 -ClientHeight 640 `
  -MapName 'Grundorf' `
  -SpawnName 'Einsteindorf Krankenhaus' `
  -AllowBackgroundWindowMessages `
  -AllowPersistentChanges
```

This uses OMSI's no-bus start mode. The helper verifies the map and spawn names
against the visible OMSI lists and waits for `Map loaded` and initial-render
log evidence. `-AllowBackgroundWindowMessages` skips foreground activation
and posts messages only to the verified OMSI dialogs. This remains
experimental; use a disposable OMSI copy. In the latest bounded Grundorf
attempt, the operator observed the requested map load successfully. OMSI also
logged `Ungültige Gleitkommaoperation: P.TL: 7` after the helper saw
map-loaded and initial-render-state entries; the helper previously treated
any logged error as fatal. It now records map-load success from those entries
and includes errors in the capture manifest for review; this revised reporting
has not yet been rerun against OMSI. Omit the switch to require foreground
verification instead; Windows may deny activation, in which case focus the
OMSI dialog during the bounded wait. The map-load path
snapshots/restores `options.cfg`, `logfile.txt`, `laststn.osn`, and
`alaststn.osn`; other generated files may still change, so use a disposable
OMSI copy.

Both client dimensions are required and cannot be combined with
`-WindowWidth` or `-WindowHeight`. The launcher accounts for window borders,
verifies the resulting client dimensions, and refuses sizes outside its
bounded-window policy rather than silently changing the requested size.
`omsi-window-state.json` records both window and client rectangles. These are
Windows coordinates, not proof of the OMSI D3D backbuffer or viewport size:
the reported off-center in-game rendering still needs a loaded-map visual
check and has not been fixed.

`omsi-current.png` is refreshed every five seconds only while the owned OMSI
main window is the foreground window; this avoids capturing unrelated desktop
content. `omsi-window-state.json`, `omsi-startup.log`, and `omsi-final.log`
record the verified window and native logs. The default capture directory is
a new timestamped folder under `captures\`. Use `-CaptureDirectory` to choose
a different, not-yet-existing output directory. `-PreflightOnly` verifies
window startup and requests a graceful close without waiting for manual map
interaction. If OMSI does not close, it terminates only the process started by
that preflight.

The script backs up and restores `options.cfg` and `logfile.txt` contents,
attributes, and write timestamps after OMSI exits. If an OMSI process remains
running despite the preflight cleanup, it leaves the exact backup directory in
the warning instead of restoring files while the process is still running.
Close that owned OMSI process before using those backups to restore the files.

## Pair with OpenBus

OpenBus already provides a disabled-by-default loopback control API for
scenario selection, state telemetry, and fixed-view captures. Start OpenBus
with a fresh capture directory and local-only port, then select the same map,
bus, HOF, date/time, and weather as OMSI:

```powershell
$env:OPENBUS_OMSI_ROOT = 'C:\Program Files (x86)\Steam\steamapps\common\OMSI 2'
$env:OPENBUS_CONTROL_HTTP = '1'
$env:OPENBUS_CONTROL_HTTP_PORT = '18080'
$env:OPENBUS_CONTROL_CAPTURE_DIR = 'C:\OpenBusTest\captures\OpenBus-side'
Start-Process -FilePath '.\build-ninja\OpenBus.exe' `
  -WorkingDirectory (Get-Location).Path
```

Use the documented `/api/v1/scenario` endpoint and wait for its job to succeed
and `/api/v1/state` to report `capture_ready`. Then issue
`POST /api/v1/commands` with `{"type":"capture_views"}` and wait for that job
to finish. The API details and validation rules are in
[GAME_CONTROL_HTTP_API.md](./GAME_CONTROL_HTTP_API.md).

Keep the two capture directories together when reviewing. The OMSI image is
the current foreground view chosen by the operator; OpenBus captures its
standard dashboard and exterior views. Align the map, bus, HOF, spawn point,
date/time, weather, camera, and view framing before drawing a visual
conclusion. These captures do not by themselves establish semantic or
pixel-exact parity.

## Current automation limit

The tested tool session could launch OMSI in a verified 1280x800 non-maximized
window after a fresh window-mode log entry, but Windows denied programmatic
foreground activation from that non-interactive session. The standalone
launcher now integrates map selection behind an explicit option. In the
latest background window-message attempt, the operator observed Grundorf load
successfully. OMSI logged `Ungültige Gleitkommaoperation: P.TL: 7` after the
map-loaded and initial-render-state log entries; the helper had treated any
logged error as fatal and did not update the capture manifest. It now records
the verified log state and preserves the logged errors in the manifest. The
launcher does not install Omsi-Extensions or modify OMSI binaries.
