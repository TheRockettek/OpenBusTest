# Experimental OMSI MCP validation server

The optional Windows x86 sidecar in `tools\OmsiRunner` uses the source of
[Omsi-Extensions](https://github.com/space928/Omsi-Extensions), pinned to
commit `7687b6623f5f74b4419695257bd2a4eef54dd93e`. It implements MCP over
stdio; it does not open a network listener or change the OpenBus executable.
It is a low-level development tool, not a finished scenario automation system.

**Trust boundary:** any client that can invoke this server's tools can read and
write arbitrary memory in the selected OMSI process, invoke exposed SDK
methods, crash OMSI, corrupt game state, or affect saved data. Only connect
trusted clients. Use a disposable test session and back up saves/settings.
Do not expose stdio through an untrusted proxy or network service.

## Build and configure

Windows needs Git, a .NET 7 SDK, and access to the pinned source and NuGet.
From the repository root:

```powershell
.\tools\OmsiRunner\Build.ps1
.\tools\OmsiRunner\Test.ps1
```

For an additional read/write regression against a disposable x86 test
process (not the game), close OMSI and run:

```powershell
.\tools\OmsiRunner\NativePlugin\BuildNative.ps1 -Framework net5.0-windows
.\tools\OmsiRunner\Test.ps1 -ProcessIntegration
```

The build clones the pinned SDK into `build-omsi-runner\Omsi-Extensions`,
rejects an incorrect revision or tracked/untracked modifications, and
publishes a self-contained win-x86 executable under
`tools\OmsiRunner\bin\Release\net7.0-windows\win-x86\publish\`. NuGet is used
to restore the x86 runtime packs. The helper is independent of the usual
OpenBus CMake build.

For a VS Code MCP configuration, replace the example path with the actual
absolute path to the published executable:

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

The server writes protocol messages only to stdout; SDK diagnostic output is
redirected to stderr. MCP `tools/list` provides machine-readable argument
schemas. The server implements protocol version `2024-11-05`.

The SDK is LGPL-3.0-only. The build includes its license in the publish
directory. A distribution must also satisfy the applicable LGPL/GPL source,
notice, and relinking requirements for its particular distribution; the
pinned upstream repository and this project's source are needed to reproduce
this combined assembly. The helper does not bundle OMSI itself.

## Attach and use SDK objects

Launch a single OMSI instance, for example with the bounded procedure in
[OMSI_COMPARISON_HARNESS.md](./OMSI_COMPARISON_HARNESS.md), and provide its
explicit PID to `attach`. The helper checks the process name, creation time,
SDK-selected PID, and handle. The upstream SDK selects a process by name, so
attachment is refused if multiple OMSI instances are present. The result
includes the executable path and SHA-256 for the evidence record; it is not a
guarantee that the SDK's hard-coded addresses match that build.

`attach` returns `globals` and `memory` handles. The latter exposes the
upstream memory object's public methods, including potentially destructive
operations; do not dispose it through `sdk_call`, as the server owns it. Use:

- `sdk_members` with a handle to list public fields, properties, and methods
  and their exact .NET type names.
- `sdk_get` to read a property or field. Primitive results appear as `value`; complex
  results become server-local object handles. For example, read `Time` from
  `globals`, then read `Hour` on the returned handle.
- `sdk_set` to assign a writable property or field with a JSON value. A field
  on a value-type handle changes the boxed local copy; assign that handle back
  to the owning SDK property to write it into OMSI.
- `sdk_call` to invoke a method. Supply its exact `parameter_types` from
  `sdk_members` and positional `arguments`. Use `{"$handle":"object-1"}`
  for an SDK object argument. For a generic method, provide `generic_types`
  in the declared order and the **constructed** .NET parameter type names.
  For example, `ReadMemory<System.UInt32>(System.UInt32)` accepts
  `generic_types: ["System.UInt32"]` and
  `parameter_types: ["System.UInt32"]`. Some .NET types, by-reference
  parameters, and methods cannot be represented by this adapter and return
  an error; this is not full upstream API coverage. SDK calls are not subject
  to the raw native-call timeout and may block.
- `sdk_index_get` and `sdk_index_set` to access SDK indexers and managed array
  elements. `sdk_members` lists index parameter types. Supply these as
  `parameter_types` and the corresponding JSON `indices`; array elements of
  complex types are returned as handles. Value-type handles are boxed copies,
  so write a modified handle back to its index when appropriate.
- `sdk_array` to construct an SDK `MemArray<storage, element>` wrapper around
  an absolute address **containing a Delphi array pointer**. Supply the
  unsigned `address` and fully qualified SDK or .NET `storage_type` and
  `element_type` names. This does not validate the pointer, layout, lifetime,
  or types; incorrect values can corrupt the game. Existing array properties
  returned by the SDK do not require this tool.
- `memory_read` and `memory_write` for absolute unsigned 32-bit addresses.
  Payloads use base64 and each operation is limited to 1 MiB. Writes can
  corrupt OMSI even if the operating system reports success.
- `status` and `detach` to inspect and release the current connection.

The generic methods expose the SDK's underlying fields, not validated
gameplay commands. In particular, setting a field with `sdk_set` does not
guarantee OMSI's simulation accepts or retains it; immediately read back
state and verify the resulting scene. SDK mappings are based on specific
native layouts and are not portable across arbitrary OMSI builds. Object
handles can become stale as the game loads maps, removes vehicles, or exits.
Do not use stale handles.

## Experimental menu-driven map loading

`open_map` drives the normal OMSI start and spawn dialogs. It is restricted to
the tested executable hash below, the 1000x768 start-dialog layout, a bounded
main window, and a foreground dialog owned by the attached process. It loads
the map **without saved buses** and requires an exact, unique displayed map
name and spawn name. It cannot yet spawn a specific bus or set time or camera.
The helper requires 64-bit Windows PowerShell when running on 64-bit Windows;
its normal execution policy must permit the published `OpenMap.ps1` script.

Start a bounded session first, attach to the PID from its
`omsi-window-state.json`, and bring the OMSI start dialog to the foreground.
Then call the MCP tool with, for example:

```json
{
  "window_state_file": "C:\\OpenBusCaptures\\omsi-rpc-run\\omsi-window-state.json",
  "map_name": "Grundorf",
  "spawn_name": "Einsteindorf Krankenhaus",
  "timeout_seconds": 180,
  "allow_persistent_changes": true
}
```

The consent flag is required: OMSI may write saves, caches, or other files
while loading. Use a disposable installation and preserve data outside it as
well. The helper waits for map-loaded and initial-render-state log entries,
then briefly checks for new OMSI errors. It reports warnings but does not
prove that assets loaded correctly or the scene rendered correctly. A
timeout, focus change, missing spawn, or error after input does not roll back
the load; inspect the game and log before retrying. Other game versions,
different dialog layouts, and non-English spawn confirmation buttons are
currently unsupported. The launcher's `input_sent` field records only input
from the launcher itself; it is not updated by this separate helper. Preserve
the tool result and OMSI log as the map-selection evidence. The corresponding command-line helper is
`tools\OmsiRunner\OpenMap.ps1`; it takes `-WindowStateFile`, `-MapName`,
`-SpawnName`, and `-AllowPersistentChanges`.

## Experimental native RPC

The optional native plugin is built from the pinned upstream plugin with
OpenBus-specific pipe names, client-PID checks, a per-connection pairing
nonce, and per-session reply queues. It is not wire-compatible with a
separately installed upstream plugin. The sidecar verifies both pipe server
PIDs against the attached OMSI PID before starting any pipe reads and checks
the pairing nonce before accepting a connection.

Build the plugin and its isolated invoker:

```powershell
.\tools\OmsiRunner\NativePlugin\BuildNative.ps1 -Framework net5.0-windows
```

It needs Visual Studio x86 C++ build tools and the pinned SDK checkout created
by `Build.ps1`. The supported framework choices are `net5.0-windows` and
`net6.0-windows` (the default); both runtimes are out of support. OMSI's
existing plugins and installed x86 runtime may constrain the framework that
can load in-process. The build helper does not install files. It stages the
invoker under a distinct name to avoid overwriting an existing
`OmsiHookInvoker.dll`. A bounded startup test completed native allocation
and freeing through this resolver.

For an opt-in bounded session, use a **new** capture path and the framework
you built:

```powershell
.\tools\OmsiRunner\RunWindowed.ps1 -Framework net5.0-windows `
    -CaptureDirectory C:\OpenBusCaptures\omsi-rpc-run `
    -ClientWidth 960 -ClientHeight 640 -EnableWindowDispatch
```

`-EnableWindowDispatch` is experimental and opt-in. If the plugin starts on
the OMSI window thread, it installs a thread timer to process native calls
even at the startup menu; otherwise it logs the failure and uses the upstream
`AccessVariable` dispatch path. A timer can run while OMSI is pumping messages
inside another operation, so even window-thread calls can be reentrant and
unsafe. Do not infer game-state readiness or thread safety from dispatch.

The capture directory's parent must already exist. The launcher refuses an
existing OMSI process, any colliding plugin file, an existing capture or
recovery inventory, and a pre-existing `omsiHookRPCPluginLog.txt` (the
upstream plugin deletes that log at startup). It creates plugin files without
overwriting, runs the bounded window harness, then removes only files it
created whose hashes still match and moves its recognized plugin log into
the capture directory. The harness separately restores OMSI options and log.
Use `-PreflightOnly` to test launch and cleanup without an interactive
session.

An interruption, modified file, cleanup failure, or OMSI still running can
leave files behind. The sibling `<capture>.plugin-recovery.json` inventory
lists the intended destinations and hashes. Close OMSI and inspect the
inventory and files before manually recovering them; the inventory describes
planned files, not proof that each file belongs to this run. Never overwrite
or delete a pre-existing or changed user file based on the inventory alone.
The window harness may separately retain its own settings backup and reports
its location if restoration could not finish.

Attach to the PID in `omsi-window-state.json`, then call `connect_native`.
`native_methods` lists names and exact argument byte counts. `native_call`
accepts `method`, `arguments_base64`, and `timeout_ms` (100--60000); its
result is a signed 32-bit value. Connection setup has a 10-second timeout.
Arguments are the upstream plugin's packed
little-endian binary representation, not JSON parameters: inspect the pinned
plugin's `ProcessCall` and SDK method implementations for field order and
types. This is a raw, dangerous interface, not a validated bus-spawn API.
The generic SDK adapter does not wire native RPC into SDK `remote` methods.

`native_invoke` calls an absolute 32-bit function `address` with unsigned
32-bit `eax`, `edx`, and `ecx` register values, `stack_args` in the order
seen by the callee (first element at `[esp+4]`), and `timeout_ms`. It accepts
at most 32 stack words and returns the signed 32-bit EAX result as `value`.
The trampoline restores its own stack for caller- or callee-cleaned
arguments; it does not support other return registers, floating-point
arguments or results, arbitrary calling conventions, or exception recovery.
The equivalent raw `InvokeBorland` request consists of 148 little-endian
bytes: address, EAX, EDX, ECX, stack count, and 32 stack words. Incorrect
addresses, ABI, lifetimes, or thread state can terminate OMSI or corrupt
memory and saves. Never treat an arbitrary call as a safe gameplay command.

A timeout or transport failure after a request starts reports **unknown
outcome**, closes the connection, and does not cancel a request already
queued inside OMSI. It may still execute later; do not blindly retry. The
plugin normally processes native calls through `AccessVariable`, which may
not be called at the startup menu; the optional dispatcher above changes
that mechanism. A successful pipe connection is not proof that native calls
are being dispatched.

The disposable-process probe verifies a successful synthetic RPC, argument
length checking, timeout/disconnect, mismatched pairing nonce, and rejection
of a pipe server in another process. It also checks native register and stack
arguments in a disposable x86 process, including zero and 32 stack words,
caller- and callee-cleaned targets, and invalid input. A bounded OMSI startup
test with window dispatch enabled completed `GetMem(4)`, wrote and read four
bytes, called `FreeMem`, and detached. A separate bounded startup test
resolved `GetCurrentProcessId` in the OMSI process, verified the target
bytes against an x86 helper, and called it through `native_invoke`; it
returned the attached OMSI PID. This validates that harmless zero-argument
call through the complete transport and plugin, not arbitrary game functions
or loaded-map behavior. No loaded-map native call has been verified.

An earlier preflight against the installed Steam copy exited during plugin
initialization both with and without `-EnableWindowDispatch`. Windows
Application Error records identify `OmsiHookRPCPluginNE.dll` with exception
`0xc0000409` at offset `0x00083ad5`; that run produced no plugin log. This
failure occurred before enabling runtime roll-forward and does not establish
that the plugin is incompatible with the installation.

A later bounded interactive run used the `net6.0-windows` plugin with
`DOTNET_ROLL_FORWARD=LatestMajor` in the OMSI launch environment. The installed
x86 .NET 11 runtime was available, and the plugin log confirmed startup,
window-thread dispatcher initialization, and a paired MCP connection. The
plugin does not report its selected runtime version, so the exact runtime
loaded in-process was not independently confirmed. With the sidecar attached
to the matching OMSI 2.3.004 process, `GetMem(4)` returned an allocation;
writing and reading back `A1 B2 C3 D4` succeeded, `FreeMem` returned zero,
and detach completed. The bounded window measured a 960x640 client area and
was not maximized. The test process exited and the launcher completed cleanup.

This verifies native RPC transport and memory allocation/freeing in the
installed OMSI session, not arbitrary game functions or loaded-map behavior.
No keyboard/mouse input was sent and no map was loaded. The SDK reported null
Map/Camera objects and a null Time object at the startup menu; attempting to
read PlayerVehicle there returned an out-of-range error. Do not treat those
startup-menu values as evidence of game-state compatibility.

For automation, after MCP initialization and attachment, invoke the
following tool calls in order, waiting for each response before proceeding:

1. `connect_native` with `{}`.
2. `native_call` with
   `{"method":"GetMem","arguments_base64":"BAAAAA==","timeout_ms":5000}`
   to allocate four bytes. Interpret the returned signed `value` as an
   unsigned 32-bit address; stop if it is zero.
3. Use `memory_write` and `memory_read` at that address to verify a known
   four-byte pattern.
4. Encode that address as four little-endian bytes in base64 and supply it
   as `arguments_base64` to `native_call` with `method` set to `FreeMem`.
5. `detach` after the result is confirmed.

Abort and record an unknown outcome on a native-call timeout; neither the
allocation nor the free should be repeated automatically. The returned
address is valid only for the attached process and allocation lifetime.

Read-only Ghidra inspection of the executable hash recorded below found a
candidate map-loading sequence in the menu handler at `0x00676a2a` through
`0x00676a52`: it assigns a selected map value to a global at `0x008617dc`,
calls `0x006e57b0`, then calls `0x006e5c0c` with the program manager at
`0x00862f28`. The latter contains the `Load map:` and `Map loaded` messages.
The preceding routine can close the active map and write `laststn.osn`; the
map-value format, lifecycle, readiness, side effects, and thread contract
have not been established. These addresses are investigation evidence for
that executable only, **not an API or a safe recipe to invoke**.

## Automated comparison status

The menu-driven map helper remains experimental. The MCP `open_map` tool
attempts to foreground the owned start dialog and verifies foreground
ownership before sending input. The standalone windowed launcher can opt into
map loading with `-MapName`, `-SpawnName`, and explicit
`-AllowPersistentChanges`. It tries to foreground the owned dialog; if
Windows blocks activation, an operator must focus it during the bounded wait.
The opt-in `-AllowBackgroundWindowMessages` mode posts only to verified OMSI
dialogs without requiring foreground; it is experimental. During the latest
bounded Grundorf attempt, the operator observed the map load successfully.
OMSI logged `Ungültige Gleitkommaoperation: P.TL: 7` after the helper had seen
map-loaded and initial-render log messages; its blanket error check previously
turned that into a failure. The helper now reports success when both log
entries are present and preserves new errors in the result and capture
manifest. It starts in no-bus mode and waits for those messages; this revised
reporting has not yet been rerun against OMSI. Neither is a
command-line or native map-loading API. There are **no verified high-level
commands** to
spawn a specified bus, set a complete date/time, or place a camera at world
coordinates. The SDK exposes some relevant fields and vehicle methods
(including `OmsiRemoteMethods.MakeVehicle` and `PlaceRandomBus`), but these
remote methods are not connected to this transport. Field units, update
rules, required synchronization and effects have not been established by
this adapter. In particular, a successful raw write is not
evidence that a map, bus, time, or camera was configured. The existing
windowed launcher can now request an exact Windows client size and records
both client and outer rectangles; it does not verify the game's render
resolution, and the reported viewport offset is not fixed.

An earlier SDK-only smoke test attached to a bounded OMSI 2.3.004 process
(executable SHA-256
`7DAB063D1F62E73B3A2C7A6AC1921D7EDF5E5DB0FBC731481D117EEC8DE7D759`),
listed global members, read `Time.Hour` both through the SDK and at its mapped
raw address, and detached. Both reads returned zero at the startup menu; no
map was loaded and no memory write or native RPC was exercised in that test.
The later RPC test above likewise stopped at the startup menu. Neither test
validates map loading, gameplay state mutation, or camera behavior.
An independent preflight requested a 960x640 client and measured an outer
window of 966x669 in the tested environment; it restored the saved
OMSI files' bytes and metadata. A separate disposable Grundorf fixture
reached the map and its initial render state through the normal menus.
At one point, D3D9 reported a 960x640 backbuffer and a viewport of
`(0, 0, 960, 640)`. This is a snapshot of current device state, not proof
that every rendering pass or the displayed image is centered. The partial
fixture had missing-asset warnings; another run reported an OMSI
floating-point error after loading, which `open_map` reported as a failure.

A further manual experiment in the partial fixture selected `MAN` /
`NL202 - EN92`, HOF `Grundorf`, number `8036`, and the `Einsteindorf
Krankenhaus` position. OMSI displayed the position dialog and logged vehicle
texture warnings, but became unresponsive after confirmation; SDK
`PlayerVehicleIndex` was `-1`. The verified fixture process was terminated
and its temporary plugin deployment was removed. This does not establish a
successful vehicle spawn or its cause. In a separate time-dialog experiment,
the requested `1988-09-19 07:55:00` did not match the game log and SDK
readback (`2000-05-07 06:06:xx`); entering text into the dialog is therefore
not a validated time-setting procedure.

Until those operations are implemented and verified, select the OMSI map and
other scenario values manually using the bounded launcher. Use the existing
[OpenBus control API](./GAME_CONTROL_HTTP_API.md) for the corresponding
OpenBus scenario. Preserve both games' executable hashes, asset inputs, map,
bus, HOF, date/time, camera settings, logs, readiness and image captures;
record any unmatched setting as a blocker. A pair of screenshots is evidence
for review, not proof of parity.
