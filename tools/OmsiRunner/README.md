# OMSI MCP sidecar

`OmsiRunner` is an optional Windows x86 MCP server for inspecting and controlling
an OMSI process through the pinned
[Omsi-Extensions](https://github.com/space928/Omsi-Extensions) SDK. It
communicates over MCP stdio; it does not open a network listener and is not
part of the OpenBus executable.

This is a low-level development tool, **not** a finished scenario automation
system. SDK reflection and raw memory/native calls are intentionally powerful
and can corrupt or crash OMSI. Use only a trusted MCP client, a disposable OMSI
copy, and data that can be lost. Do not expose this server through an untrusted
proxy or network service.

For the detailed investigation history, validation evidence, and limitations,
see [the OMSI MCP validation notes](../../Docs/OMSI_MCP_VALIDATION.md).

## Requirements

- Windows, Git, and the .NET 7 SDK.
- Internet access to clone the pinned upstream revision and restore NuGet
  packages on the first build.
- Visual Studio C++ x86 build tools only if building the optional native RPC
  plugin.
- For native RPC, an OMSI installation compatible with the plugin's x86
  runtime. The plugin build script supports .NET 5 and .NET 6 targets; both
  runtimes are out of support. If the matching x86 runtime is unavailable,
  `DOTNET_ROLL_FORWARD=LatestMajor` may allow the .NET 6 plugin to use an
  installed later x86 runtime. This must be set in the PowerShell process
  that launches OMSI; verify plugin startup in its log rather than assuming
  roll-forward succeeded.

## Build and smoke-test the MCP server

Run these commands from the repository root in PowerShell:

```powershell
.\tools\OmsiRunner\Build.ps1
.\tools\OmsiRunner\Test.ps1
```

`Build.ps1` checks out Omsi-Extensions at
`7687b6623f5f74b4419695257bd2a4eef54dd93e` into
`build-omsi-runner\Omsi-Extensions`, verifies that checkout is unmodified, and
publishes a self-contained win-x86 server here:

```text
tools\OmsiRunner\bin\Release\net7.0-windows\win-x86\publish\OmsiRunner.exe
```

The published output includes `OpenMap.ps1` and the upstream license. The
build is separate from the OpenBus CMake build.

## Configure an MCP client

For VS Code, add a stdio server entry to `.vscode\mcp.json` (or the MCP
configuration used by your client). Replace the executable path with its
absolute path:

```json
{
  "servers": {
    "omsi": {
      "type": "stdio",
      "command": "C:\\OpenBusTest\\tools\\OmsiRunner\\bin\\Release\\net7.0-windows\\win-x86\\publish\\OmsiRunner.exe"
    }
  }
}
```

The server implements MCP protocol version `2024-11-05`; tool schemas are
available through `tools/list`. Protocol messages are written to stdout and
SDK diagnostics to stderr. Restart or reload the MCP client after changing
the configuration.

## Start a bounded OMSI session

The server does not launch OMSI for `attach`. Start it separately and retain
the PID. For a windowed validation session, the repository launcher can bound
the client area, record a window-state file, and restore the installation's
settings/log after OMSI exits.

For SDK-only inspection, follow the operator-assisted procedure in
[OMSI_COMPARISON_HARNESS.md](../../Docs/OMSI_COMPARISON_HARNESS.md).

For native RPC, first build the optional plugin:

```powershell
.\tools\OmsiRunner\NativePlugin\BuildNative.ps1 -Framework net6.0-windows
```

This builds files but does not install them. To start a disposable,
window-bounded session with temporary plugin deployment, use a **new** capture
directory whose parent already exists:

Use a dedicated PowerShell window for this disposable test. The environment
setting is inherited by OMSI and its in-process plugin:

```powershell
$env:DOTNET_ROLL_FORWARD = 'LatestMajor'
.\tools\OmsiRunner\RunWindowed.ps1 `
    -Framework net6.0-windows `
    -CaptureDirectory C:\OpenBusCaptures\omsi-mcp-run `
    -ClientWidth 960 -ClientHeight 640 `
    -EnableWindowDispatch
```

Close the dedicated PowerShell window after the test, or restore its previous
`DOTNET_ROLL_FORWARD` value.

`-EnableWindowDispatch` is experimental and required for the demonstrated
startup-menu native calls. It uses a window-thread timer and may be reentrant;
it is not a guarantee of game readiness or thread safety. The launcher refuses
existing OMSI processes, colliding plugin files, or pre-existing capture and
recovery paths. It removes only its own unchanged plugin files after OMSI
exits. Do not interrupt cleanup. If it reports a recovery inventory, inspect
it and the actual files before taking any manual cleanup action; never
overwrite or remove files merely because they appear in that inventory.

To check launch and cleanup without leaving an interactive session, add
`-PreflightOnly`. Consult [the validation notes](../../Docs/OMSI_MCP_VALIDATION.md)
for the complete setup and recovery procedure.

## Launch directly into a map

The windowed launcher can optionally automate the no-bus start path and choose
an exact spawn location after OMSI starts. Use the exact map and spawn names
shown by OMSI. This does not start a bus or timetable:

```powershell
.\tools\OmsiWindowedValidation.ps1 `
    -CaptureDirectory C:\OpenBusCaptures\grundorf `
    -ClientWidth 960 -ClientHeight 640 `
    -MapName 'Grundorf' `
    -SpawnName 'Einsteindorf Krankenhaus' `
    -AllowBackgroundWindowMessages `
    -AllowPersistentChanges
```

The helper verifies the owned OMSI 2.3.004 process and bounded-window state.
By default, it asks Windows to foreground the owned start and spawn dialogs.
If activation is blocked, focus the bounded OMSI dialog during the configured
timeout (30 seconds by default); no dialog input is sent until the correct
owned window is verified as foreground. With
`-AllowBackgroundWindowMessages`, it skips foreground activation and posts
messages only to OMSI-owned dialogs after checking their PID and bounds. This
mode remains experimental; use a disposable OMSI copy and inspect the
capture/log. In the latest bounded
Grundorf attempt, the operator observed the requested map load successfully.
OMSI also logged `Ungültige Gleitkommaoperation: P.TL: 7` after the helper had
seen map-loaded and initial-render-state entries; the helper previously
treated any logged error as fatal. It now reports the map as loaded when both
log entries are present and includes logged errors in `map_load_errors` for
review. This revised reporting has not yet been rerun against OMSI. It sends
no system-wide keyboard or mouse input. The MCP `open_map` tool remains
foreground-only.

Map loading may update saves or generated files, so `-AllowPersistentChanges`
is mandatory. The launcher snapshots and restores `options.cfg`, `logfile.txt`,
`laststn.osn`, and `alaststn.osn` for this path, but it does not back up every
possible map cache or generated asset. Use a disposable OMSI copy for
validation. `-PreflightOnly` cannot be combined with map loading.

## First MCP interaction

There must be exactly one running OMSI process. The upstream SDK selects by
process name, so attaching when multiple OMSI processes are running is refused.
Call the tools in this order:

1. `attach` with the OMSI process ID.
2. `status` to confirm that the sidecar is attached to the expected PID.
3. Use SDK tools with the returned `globals`, `memory`, or subsequent
   `object-N` handles.
4. Call `detach` when finished.

Example `tools/call` request to attach:

```json
{
  "name": "attach",
  "arguments": {
    "pid": 1234
  }
}
```

The response includes the selected executable path, SHA-256, PID, start time,
and handles named `globals` and `memory`. Confirm the executable hash and
process identity before using any write or native-call tool. Handles belong to
the current sidecar session and can become stale when OMSI changes maps,
vehicles, or exits.

## Available tools

| Tool | Required arguments | Purpose |
|---|---|---|
| `attach` | `pid` | Attach to the sole OMSI process and return identity/evidence. |
| `status` | none | Report attachment and native RPC connection state. |
| `detach` | none | Close native RPC and release the SDK process handle. |
| `sdk_members` | `handle` | List public SDK properties, fields, indexers, and methods with exact .NET types. |
| `sdk_get` | `handle`, `member` | Read an SDK property or field. |
| `sdk_set` | `handle`, `member`, `value` | Write an SDK property or field. |
| `sdk_call` | `handle`, `member`, `parameter_types`, `arguments`; optional `generic_types` | Invoke a public SDK method by exact .NET signature. |
| `sdk_index_get` | `handle`, `parameter_types`, `indices` | Read an SDK indexer or managed array element. |
| `sdk_index_set` | `handle`, `parameter_types`, `indices`, `value` | Write an SDK indexer or managed array element. |
| `sdk_array` | `address`, `storage_type`, `element_type` | Wrap an absolute address containing a Delphi array pointer. |
| `memory_read` | `address`, `length` | Read 1–1,048,576 bytes from an absolute process address. |
| `memory_write` | `address`, `data_base64` | Write 1–1,048,576 bytes to an absolute process address. |
| `connect_native` | none | Connect to the paired optional native plugin pipes. |
| `native_methods` | none | List native RPC methods and required argument-byte lengths. |
| `native_call` | `method`, `arguments_base64`, `timeout_ms` | Send a raw packed-binary native RPC request. |
| `native_invoke` | `address`, `eax`, `edx`, `ecx`, `stack_args`, `timeout_ms` | Invoke an arbitrary x86 function through the plugin trampoline. |
| `open_map` | `window_state_file`, `map_name`, `spawn_name`, `timeout_seconds`, `allow_persistent_changes` | Experimental foreground menu automation for loading a map and selecting a spawn point. |

Tool results are returned as text containing JSON. Primitive SDK values are
returned as `{"value": ...}`; complex SDK objects are returned as handles.
Pass an object handle as an SDK method argument using
`{"$handle":"object-1"}`. Use `sdk_members` to discover exact method/indexer
parameter types before calling them. For generic methods, set `generic_types`
to the concrete .NET types in declaration order. Not all .NET parameter forms
are supported; by-reference parameters and some SDK operations cannot be
invoked.

For example, to inspect the SDK `Time` object, call `sdk_get` with
`{"handle":"globals","member":"Time"}`, then call `sdk_members` and `sdk_get`
on the returned handle. Reading a field does not mean the value is current or
that writing it will make OMSI retain the change.

### Map-load example

`open_map` is a build-specific menu automation experiment, not a general
loader. Before calling it:

- Start OMSI in the tested windowed layout and bring its start dialog to the
  foreground.
- Attach to that same PID.
- Use a state file created by the bounded launcher for the current process.
- Use the tested OMSI executable and layout; see the detailed validation
  notes for their exact restrictions.
- Use a disposable installation. Set `allow_persistent_changes` to `true`
  only after accepting that OMSI can write saves or generated files.

Example:

```json
{
  "name": "open_map",
  "arguments": {
    "window_state_file": "C:\\OpenBusCaptures\\omsi-mcp-run\\omsi-window-state.json",
    "map_name": "Grundorf",
    "spawn_name": "Einsteindorf Krankenhaus",
    "timeout_seconds": 180,
    "allow_persistent_changes": true
  }
}
```

The helper selects the no-buses startup mode and requires unique exact map and
spawn names. It waits for map-loaded and initial-render log entries and
includes newly logged errors in its result. A successful response is not proof
of correct rendering or complete assets. Failures after input can leave OMSI
partially changed; inspect its UI and log before any retry. The tool does
**not** spawn a specific bus or set time or camera.

### Native RPC example

Native RPC requires the optional plugin built and deployed by `RunWindowed.ps1`.
Call `connect_native` first, then `native_methods` to inspect the available
method names and exact binary argument lengths. A minimal allocation call is:

```json
{
  "name": "native_call",
  "arguments": {
    "method": "GetMem",
    "arguments_base64": "BAAAAA==",
    "timeout_ms": 5000
  }
}
```

This requests four bytes and returns a signed 32-bit result containing the
address. Stop if it is zero. Only use memory read/write on a confirmed
allocation, verify a known pattern, and free it exactly once using the
upstream method's packed little-endian arguments. Never automatically retry
after a timeout: a request already queued in OMSI may still run.

`native_call` arguments are raw binary, not JSON SDK arguments. `native_invoke`
uses the x86 Borland-register/stack trampoline; stack arguments are DWORDs in
callee order, with the first at `[esp+4]`. The trampoline does not support
arbitrary ABIs, floating-point arguments/results, other return registers, or
exception recovery. Incorrect addresses, argument layouts, or call timing can
crash OMSI or corrupt its memory. Do not use either tool as an unverified
gameplay API.

## Safety and known limitations

- The API exposes arbitrary OMSI process memory writes and native calls.
  Correct MCP framing does not make these operations safe.
- SDK types and offsets come from the pinned upstream project and are not
  guaranteed to match every OMSI executable. `attach` reports a hash; it does
  not certify compatibility.
- An earlier native-plugin preflight on the installed Steam copy exited
  during initialization in `OmsiHookRPCPluginNE.dll` with exception
  `0xc0000409`. A later bounded session with
  `DOTNET_ROLL_FORWARD=LatestMajor` started the plugin and completed an
  allocation/write/read/free RPC smoke test. The plugin did not report the
  exact runtime it loaded, and the test did not load a map; see the validation
  notes for evidence and remaining limits.
- SDK writes are not verified gameplay commands. Read state back and inspect
  the game, logs, and scene; OMSI may overwrite a field or require lifecycle
  work the SDK does not perform.
- A native-call timeout or transport failure after sending has an **unknown
  outcome**. It closes the connection but does not cancel queued work.
- Map loading is restricted to the tested OMSI 2.3.004 executable/layout.
  There is no verified command here for exact bus spawning, time/date changes,
  camera position/angles, or paired OpenBus/OMSI captures.
- The requested client window size is not proof of the game's render
  resolution or that the image is centered. The off-center image concern
  remains unresolved.
- Object handles can become stale after game state changes. Detach and
  re-attach or reacquire handles when the map or vehicle lifecycle changes.

## Tests and further reading

Run the MCP protocol smoke test with:

```powershell
.\tools\OmsiRunner\Test.ps1
```

The disposable-process integration tests are optional and require building the
native plugin first:

```powershell
.\tools\OmsiRunner\NativePlugin\BuildNative.ps1 -Framework net5.0-windows
.\tools\OmsiRunner\Test.ps1 -ProcessIntegration
```

These tests do not establish end-to-end map rendering or gameplay behavior.
For further constraints, evidence, and recovery guidance, see
[OMSI_MCP_VALIDATION.md](../../Docs/OMSI_MCP_VALIDATION.md) and
[OMSI_COMPARISON_HARNESS.md](../../Docs/OMSI_COMPARISON_HARNESS.md).
