# Audio configuration: incomplete support

Scope: player/AI sound references in `.bus` files, sound CFG records, playback/trigger behavior, and audio file decoding. OpenBus has a working player sound path, but it does not implement the complete OMSI sound contract.

## Sound CFG records

| Keyword / family | Status | Current boundary |
| --- | --- | --- |
| `[sound]`, `[trigger]` | Active subset | Files, base gain, trigger aliases, and one-shot/loop playback are supported. An unknown trigger is logged and does not play. This does not mean every trigger name used by OMSI scripts exists in the loaded bank. |
| `[loop]`, `[looped]`, `[noloop]` | Active subset | These markers change the configured sound's loop state. Full native trigger/channel ownership parity is not established. |
| `[viewpoint]` | Active subset | Sound playback uses the exterior/interior/non-player mask. Player-vehicle exterior sounds use the script's `Snd_OutsideVol` gain inside the bus; non-player vehicle sounds heard inside use the player's same listener-side gain. Zero keeps exterior sources excluded. |
| `[3d]` | Partial | Local source positions are transformed by each vehicle's world pose and updated as it moves, against a world-space listener. Exterior and non-player sounds use inverse-distance rolloff with a 4 m reference distance and at least a 60 m max distance; larger authored `[3d]` ranges are preserved. This gives approximately 20% gain at 20 m and 10% at 40 m, before configured sound gain. Player-vehicle sounds disable distance rolloff in the interior mix and keep listener orientation aligned with the bus, so looking around does not pan cabin sources away. Ambient definitions using the same file retain independent positions and controls. Full OMSI spatialization, attenuation, orientation, and per-record field semantics are not verified. |
| `[volcurve]`, `[pnt]` | Partial | Triggered sounds and ambient loops multiply the outputs of named curves evaluated against their script variables. Active player and AI triggered voices with named curves update as variables change; an unnamed or `-1` trigger curve retains the existing stack-value fallback. Complete curve/control semantics and OMSI parity remain unverified. |
| `[conditionSingle]` | Active subset | A single variable comparison can gate a sound; comparison codes 0–5 are supported. More complex condition/group logic is not provided. |
| `[loopsound]` | Partial | Untriggered ambient loops can respond to a control variable, curve, and condition. Only a subset of the serialized fields is used; sample-rate/mode and other native loop semantics are not fully implemented. |
| Start/loop/end filename families | Heuristic | `_start`, `_loop`/`-loop`, and `_end` naming is used to infer loop pairing/stopping. This is an OpenBus heuristic, not confirmed OMSI behavior. |
| Same-file retrigger | Partial | OpenBus defaults to a `KeepPlaying` policy and updates a live source; exact native OMSI retrigger behavior has not been validated. |

Unknown authored triggers remain a content gap rather than a missing CFG keyword. The installed ADL E200 and AEG examples contain script events and sound-CFG `[trigger]` records for `ev_bremse_hup`, `ev_bremszischen`, `ev_kompressor_ein`, and `ev_schluessel_steck`. `Vehicle` forwards script event names to the selected sound bank, which performs case-insensitive lookup; `SoundEngineProbe` covers those names with a fake playback backend as well as the unknown-trigger no-op. This confirms OpenBus configuration-path handling, but not which bank the previously reported Cotterell vehicle selects, live event timing, or audible native parity.

The DL05's sound-volume script derives `Snd_OutsideVol` from its doors and driver
window. Ambient exterior loops update their gain as those openings move and stop
when it returns to zero; newly triggered exterior sounds use the same multiplier.
Non-player vehicle sounds heard from the player interior use that same listener
mix, so passing traffic is attenuated by the player's closed windows and becomes
more audible as they open. Interior sounds and the exterior camera retain their
configured gain. This is a volume mix, not acoustic occlusion or low-pass filtering.

## BUS audio references

- `[sound]` loads the player sound CFG and is connected to the player sound bank.
- `[sound_ai]` is parsed and its path retained. AI vehicle construction selects that bank when configured and falls back to `[sound]` otherwise; `VehicleConfigProbe` verifies the selection and fallback.
- Complete OMSI AI sound-trigger/state production and AI-specific playback parity remain incomplete.

## Audio file decoding and playback limits

The current backend decodes RIFF/WAVE PCM (8-, 16-, 24-, or 32-bit) and 32-bit IEEE-float audio, with mono or stereo channels, then plays through OpenAL. Compressed/non-WAV formats such as Ogg Vorbis or MP3 are not decoded by this path. OpenAL listener/source positions and optional Doppler are active; these backend capabilities do not establish complete OMSI sound-CFG semantics.

Stereo vehicle clips are downmixed to mono for positional attenuation and panning
(OpenAL stereo buffers otherwise play non-positionally). Non-player vehicles use
the non-player viewpoint mask for triggered and ambient sounds. Inactive or
despawned vehicles stop all their owned sources. Routine per-trigger and silent-skip
messages are suppressed; successful start/movement diagnostics are emitted only
when the listener is within the source's effective max distance.

The `NoSound` system variable reports whether OpenAL context initialization
succeeded. It does not detect subsequent device loss or failures of individual
clips. Linux probes exercise successful null-device and failed-device startup.

## Evidence and related pages

Implementation references: [VehicleSoundBank.cpp](../src/audio/VehicleSoundBank.cpp), [VehicleSoundBank.h](../src/audio/VehicleSoundBank.h), [SoundEngine.cpp](../src/audio/SoundEngine.cpp), and [VehicleConfigLoader.cpp](../src/config/VehicleConfigLoader.cpp). Regression coverage is in [SoundEngineProbe.cpp](../tests/SoundEngineProbe.cpp). BUS/model limitations are documented in [BUS status](IMPLEMENTATION_STATUS_BUS.md); see the [configuration status index](CONFIGURATION_IMPLEMENTATION_STATUS.md) for all file families.
