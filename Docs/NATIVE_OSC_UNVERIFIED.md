# Native OSC syntax requiring verification

## Berlin-300 Soundbox script has top-level statements

- Installed script:
  `Sceneryobjects\Berlin-300 Objekte\Extern\BHD\Sounds\script\Soundbox_Stadt_1.osc`
- Its `{frame}` block ends at line 21. Additional statements begin at line 24
  and continue through a final `{end}` at line 36 without an opening block
  marker.
- The native OSC compiler reports `unsupported top-level OSC content at line
  24` for the two Berlin-300 Soundbox scenery objects that reference this
  script.
- The validation run explicitly selected the native backend. Compilation
  failed and the affected Soundbox behavior did not run. The existing
  `OpenBusScriptTextureRuntimeProbe` passes its regression case that verifies a
  native compile failure does not execute generated Lua; Lua is tested only
  when explicitly selected.

The trailing statements look like another time-driven frame body, but treating
them as an implicit `{frame}` block would invent syntax and execution behavior.
Confirm the script against native OMSI or authoritative OSC documentation before
changing the compiler. Do not silently wrap top-level statements or fall back to
Lua.

## BotW U-Bhf Ruhleben script has top-level statements

- Installed script:
  `Sceneryobjects\iomex objects\U Ruhleben\script\u_ruhleben.osc`
- A native HTTP run for BotW 2.9 reports
  `unsupported top-level OSC content at line 44` while the map itself reaches
  `ready` and produces a capture.
- The affected scenery-script behavior is not executed. The successful map
  state does not establish that the object is fully supported, and Lua fallback
  remains disabled unless explicitly selected.

Inspect the script structure against native OMSI or authoritative OSC syntax
before changing compilation behavior.
