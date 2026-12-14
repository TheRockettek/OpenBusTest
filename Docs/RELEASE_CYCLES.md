# OpenBus Release Cycles and Swarm Plan

## Purpose and source of truth

This plan turns the implementation checklist in [TODO.md](../TODO.md) into
dependency-ordered release cycles that can be staffed by parallel work swarms.
TODO.md remains the authoritative feature checklist; this document owns cycle
order, parallel boundaries, and release gates. Update both when scope or a
blocker changes.

The plan is an execution proposal, not a release certification. The current
backlog is broad and many `[~]` entries mean implementation exists but runtime,
edge-case, or native-parity evidence is still incomplete. Do not convert an
evidence gap into a completed feature by changing wording alone.

### Planning snapshot

As of 2026-12-14, TODO.md contains 186 checklist entries: 7 `[x]`, 176 `[~]`,
and 3 `[ ]`. The final `[ ]` is the overall completion gate. There are no
explicit priority labels in the checklist, so the priorities and cycle order
below are assigned by release risk and dependency, not by an existing product
commitment.

The current release-readiness report records representative successful
scenarios but not full corpus validation or OMSI parity. It reports installed
corpora of 48 maps, 761 vehicle configurations, and 79,988 scenery objects.
Map dependency scans remain incomplete, and documented asset, runtime, and
platform gaps remain. See
[RELEASE_READINESS_UNVERIFIED.md](./RELEASE_READINESS_UNVERIFIED.md) for the
evidence and current limitations.

## Priority policy

Use these priorities when splitting checklist entries into executable cards:

| Priority | Meaning | Scheduling rule |
|---|---|---|
| **P0 — release safety** | Crashes, data corruption, unbounded waits, unsafe physics, thread-ownership violations, or failures that prevent starting/capturing a supported scenario. | First available implementation and validation capacity. Block a release candidate if unresolved. |
| **P1 — core supported runtime** | Correct player controls, vehicle/map startup, collision and streaming, timetable eligibility, or a documented supported path that fails in a representative scenario. | Complete before broad compatibility work; include focused regressions and a runtime smoke. |
| **P2 — compatibility breadth** | Config/parser coverage, map and vehicle corpus validation, traffic lifecycle, and documented feature completeness. | Run in parallel by ownership area after P0 interfaces are stable. |
| **P3 — fidelity and optional capability** | Visual/native parity, broader performance work, or optional bake functionality that is not needed for authoritative source loading. | Do not displace P0/P1. Keep parity claims qualified until reference evidence exists. |

An item can have implementation priority and still be **blocked**. Blocking
conditions such as missing reference assets, inaccessible OMSI runtime,
unresolved native semantics, or incomplete dependency closure must be recorded
on the work card; they are not permission to infer behavior.

## Cycle sequence

Timeboxes are planning defaults, not delivery promises. Use a two-week cycle for
feature work and a one-week stabilization/release-candidate cycle. Re-estimate
after Cycle 0 once swarm capacity and runtime access are known.

### Cycle 0 — Backlog packaging and release gates

**Goal:** make the existing checklist schedulable without starting overlapping
implementation work.

**Work**

- Split each remaining `[~]` and `[ ]` entry into bounded cards with an
  observable acceptance condition, focused probe, runtime evidence (if needed),
  owning module/files, dependencies, and a named blocker or `none`.
- Separate implementation cards from evidence-only cards. Preserve `[~]` until
  both required implementation and evidence are complete.
- Attach current build/test commands and representative map/vehicle/HOF
  scenario inputs to the cards that need them.
- Identify shared-file hotspots and assign one integration owner per hotspot
  before parallel code work starts.

**Swarm lanes:** one triage lane per TODO section; no two lanes rewrite the same
checklist entry or edit the same source files. A release coordinator resolves
duplicate work and dependency order.

**Exit gate:** every active checklist item has a priority, owner area,
acceptance condition, dependencies, and status (`ready`, `in progress`,
`evidence blocked`, or `implementation blocked`). The two currently unchecked
features remain blocked until their documented prerequisites are met.

#### Initial swarm-selected card batch

The first read-only triage swarm identified these bounded local cards. This is
the initial execution batch, not a claim that all 186 checklist items have been
decomposed:

| Card | Priority | Scope and acceptance | Status |
|---|---|---|---|
| **OB-WEATHER-CABIN** | P1 | Verify independent per-vehicle fallback temperature, scriptless convergence toward ambient, authored-script precedence, and finite deterministic zero-timegap updates. Add only missing focused regression coverage or fix a directly related defect. | Verified locally: `OpenBusScriptInputRuntimeProbe` passes two-vehicle isolation, ambient convergence, authored-script precedence, and 64 finite, unchanged zero-timegap updates. No runtime defect found; native thermal-rate parity remains open. |
| **OB-TEXT-ENCODING** | P2 | Verify deterministic Windows-1252 and malformed-byte behavior in text displays, while preserving alignment 0–5, grid spacing, and authored texture behavior. Add only missing local tests or a narrowly required fix. | Verified locally in `src/scripting/ScriptTextures.cpp` with synthetic-font assertions in `OpenBusMapPlacementLabelProbe`: UTF-8/Windows-1252 equivalence and deterministic malformed-byte output pass through the shared script text-texture path used by vehicles. This is not a full vehicle render; native font/image parity remains open. |
| **OB-C0-AI-01** | P1 | Verify presence-only `[useLowAIList]`, `[AIPriorityScheduled]` bounds/defaults, filename precedence, and priority eligibility without changing undersized-pool policy. | Verified locally: `OpenBusMapAiSettingsProbe` builds and passes. Native Chrono/source-file interaction and exact allocation parity remain open. |
| **OB-MAP-ASSET-AUDIT** | P2 | Run the existing dependency checker on one representative map and a valid Chrono transition; record inputs, findings, completeness, and exit status. Do not call the map bake-ready while dependencies remain unresolved. | Execution complete: Bad Karlstein, OMSI Steam app build 26942573, 69 tiles, four independent Chrono variants, one date-selected timetable state, 1,376 findings, exit 1 / incomplete. The audit card is done; dependency closure and bake readiness remain blocked. |
| **OB-C0-MAP-01** | P2 | Compare one representative map's surface-placement diagnostics with `OPENBUS_MAP_SURFACE_HEIGHT_FALLBACK` disabled and enabled; preserve floating/buried/aligned categories. | Executed on Bad Karlstein (OMSI 2.2.032): 69 tiles, 213 placements. Fallback changed aligned 14→15 and terrain-relief-crossing 19→18; floating 7, buried 0, spline-aligned 172, and incomplete terrain-hole 1 stayed unchanged. Both runs exited 1 due to warnings/incomplete checks; no native parity claim. |
| **OB-C0-TC-01** | P1 | Run focused traffic-control probes for selected-time initialization, stop/jump conditions, player `[approachdist]`, and rule/group priorities. | Focused traffic runtime, model/SCO config, and 10 junction/following probes passed. The parsed player `[approachdist]` runtime-consumption gap was closed locally by **OB-C1-APPROACHDIST-RUNTIME**. Turning-approach, stop-line, and native right-of-way parity remain open. |
| **OB-C1-APPROACHDIST-RUNTIME** | P1 | Add a focused end-to-end regression proving a parsed player `[approachdist]` reaches runtime signal-request/stop behavior, including threshold boundaries and default behavior. | Verified locally: `OpenBusPlayerSignalApproachProbe` parses SCO fixtures, exercises production request logic, and passes configured 12.5 m/default 50 m boundary, inside, and outside cases. `OpenBus` and the probe build; 1/1 test passes. Native stop-line semantics and parity remain open. |
| **OB-WEATHER-WETNESS** | P1 | Verify bounded/finite front, normal, and wiped wetness; continuous, intermittent, and washer clearing; zero-timegap stability; and authored-script precedence. Keep rain/shelter/wind/visual parity limits explicit. | Verified locally: non-finite starting wetness is sanitized before clamping; the focused probe passes bounds, wiper modes, washer clearing, zero-timegap stability, and authored precedence on native OSC and Lua. Rain/snow, sheltered/indoor, wind, vehicle-motion, and washer-visual semantics remain open. |

**OB-MAP-ASSET-AUDIT evidence record:** the audit ran against OMSI Steam app
build `26942573` (`appmanifest_252530.acf`); no map-specific revision was
available. It scanned 69 Bad Karlstein tiles, four independent Chrono tile
variants, and one date-selected timetable state for `Wanderbus_1979`
(`1979-04-01` through `1979-10-31`). It found 1,376 issues: 1,163 unsupported
sections, 136 unsupported tile sidecars, 30 unclassified map files, nine
unsupported map companions, four unclassified Chrono files, and 34 other
findings. The checker returned exit code 1 and `complete=false`.

```powershell
& "C:\Users\blane\Desktop\OpenBusTest\build-ninja\OpenBusMapAssetCheck.exe" `
  "C:\Program Files (x86)\Steam\steamapps\common\OMSI 2\maps\Bad Karlstein" `
  "C:\Program Files (x86)\Steam\steamapps\common\OMSI 2"
```

**OB-C0-MAP-01 commands:** run once with each fallback value; the checker
reported 1,390 positioning-input issues and one incomplete/indeterminate
terrain-hole case in both runs. The only classification delta was one
terrain-relief crossing becoming aligned.

```powershell
$env:OPENBUS_MAP_SURFACE_HEIGHT_FALLBACK='0'
.\build-ninja\OpenBusMapModelPositionCheck.exe `
  'C:\Program Files (x86)\Steam\steamapps\common\OMSI 2' `
  --map 'C:\Program Files (x86)\Steam\steamapps\common\OMSI 2\maps\Bad Karlstein'
$env:OPENBUS_MAP_SURFACE_HEIGHT_FALLBACK='1'
.\build-ninja\OpenBusMapModelPositionCheck.exe `
  'C:\Program Files (x86)\Steam\steamapps\common\OMSI 2' `
  --map 'C:\Program Files (x86)\Steam\steamapps\common\OMSI 2\maps\Bad Karlstein'
```

**OB-C0-TC-01 commands and gaps:**

```powershell
ctest --test-dir build-ninja --output-on-failure -R `
  '^(OpenBusMapTrafficRuntimeProbe|OpenBusModelConfigProbe|OpenBusSceneryObjectConfigProbe)$'
ctest --test-dir build-ninja --output-on-failure -R `
  'OpenBusMapTraffic(IncrementalLaneNetwork|TJunction|JunctionSubstep|RightOfWay|PriorityOrder|DenseQueue|MixedQueue|OppositeLane|CloseFollower|LowSpeedStop)Probe'
```

The three core tests and ten focused traffic tests passed. Model/SCO probes
verify `[approachdist]` parsing, and the traffic runtime probe uses a zero
approach distance in one request case; neither proves player runtime
consumption of a parsed value. Add that focused test before closing this card.

These are deliberately narrower than the broader weather, display, and
dependency-closure epics. Native cabin rates, OMSI font/image parity, unresolved
asset semantics, and complete bake readiness remain separate evidence gates.

### Cycle 1 — Core runtime stability

**Goal:** protect the source-loading gameplay path and core player experience.

| Swarm lane | Scope | Dependencies and exit evidence |
|---|---|---|
| Physics and wheel contract | TODO sections 1–2: deterministic wheel/suspension bounds, player-bus coupling, ODE/render pose contract. | Focused physics and camera probes; Windows Clang build; representative MAN DL05 and E400 runtime checks where assets are available. Never claim native stability parity from synthetic probes alone. |
| Map streaming and collision | TODO section 6 map loading/collision work: worker preparation, render-thread publication, active-window transitions, collision lifetime and retry behavior. | Existing streaming/collision probes plus a representative map traversal. Keep Diligent resource mutation on the render thread and ODE publication on the owning simulation thread. |
| Player controls and trip selection | TODO sections 5–6: input behavior, HOF matching, player timetable eligibility and cancellation. | Input and lifecycle probes; validate a selected map/HOF/bus/date pair. Player eligibility must remain independent of AI route construction. |

**Cycle gate:** focused probes pass, the `OpenBus` target builds, and at least
one representative map/bus scenario reaches `capture_ready` without an
unexplained error. Any native or asset-specific comparison not run stays
explicitly open.

### Cycle 2 — Map, asset, and traffic correctness

**Goal:** reduce compatibility and lifecycle failures while keeping map and
traffic behavior diagnosable.

| Swarm lane | Scope | Parallel boundary |
|---|---|---|
| Asset dependency closure | TODO section 6, map asset validation/baking prerequisite: supported transitive references, runtime-selected variants, Chrono inputs, parse/access errors, and explicit unsupported findings. | Own the validator, inventory, and related probes. Do not implement the production baker until the readiness criteria in [MAP_BAKING.md](./MAP_BAKING.md) are met. |
| AI traffic and junctions | TODO section 6: connected routes, following, swept footprints, reservations, signal requests, population transitions and articulated AI approximation. | Own map traffic/runtime and traffic probes. Keep native right-of-way and sign semantics blocked where evidence is absent. |
| Timetable and passenger flow | TODO sections 5–6: HOF/timetable matching, passenger paths, schedules and service lifecycle. | Own timetable/passenger files and probes. Pair validation must specify date and HOF; do not infer player-trip failure from AI route availability. |
| Config and corpus audit | TODO sections 5–6: BUS/SCO/CFG keyword classification, malformed input handling, audit diagnostics and representative installed-asset findings. | Work from parser evidence and focused fixtures; do not convert opaque or decomp-dispatch-only records into guessed runtime behavior. |

**Cycle gate:** selected map/HOF and traffic probes pass; asset scans report
their completeness honestly; representative map scenarios finish with
actionable diagnostics. The map corpus is not certified until the full scan is
complete and unresolved findings are classified.

### Cycle 3 — Vehicle, display, weather, and rendering completeness

**Goal:** close implementation gaps in supported vehicle and rendering
features, then collect evidence separately from implementation.

| Swarm lane | Scope | Parallel boundary |
|---|---|---|
| Vehicle configuration/runtime | TODO sections 5 and 7: supported BUS/model keywords, couplings, control transfer, registration and driver/passenger behavior. | Own vehicle configuration/runtime and dedicated probes; coordinate public config types before changes cross into physics or rendering. |
| Materials and dynamic displays | TODO sections 3–4: material items, textures, text displays, illumination, decals and configured visual states. | Own renderer/material/display paths and generated GPU probes. Avoid editing frame-loop orchestration unless assigned to the integration owner. |
| Weather and lighting | TODO lighting/weather development plan: shared weather state, sun inputs, clouds/fog/precipitation, transitions and surface effects. | Own weather domain and shaders/probes where possible. Map-derived coordinates, timezone, native fog semantics, and parity remain gates until evidenced. |
| Humans and audio | TODO sections 5–6: configured human models, passenger/driver animation, sound references and supported spatial/control behavior. | Keep CPU preparation on workers and graphics resource creation on the render thread; use representative map captures for visual claims. |

**Cycle gate:** implementation probes pass and each supported behavior has a
clear runtime acceptance case. Generated GPU tests prove shader invariants, not
installed-asset visual parity; remaining visual/native checks stay in the
release evidence lane.

### Cycle 4 — Optional bake, performance, and platform hardening

**Goal:** add optional acceleration only after it can be safely bypassed, and
measure performance without compromising the authoritative source path.

| Work item | Entry condition | Exit condition |
|---|---|---|
| Map bake builder and runtime cache | Complete dependency closure, supported serializers for all required runtime data, and an explicit schema/capability contract. Until then this is **blocked**, not a parallel implementation target. | Stale, corrupt, missing, unsupported, or interrupted bakes fall back to source loading; no partial archive is published; dynamic/Chrono behavior is preserved. |
| Performance and streaming | Cycle 1 runtime correctness is stable; benchmark inputs and machine/configuration are recorded. | Cold/warm load, stalls, CPU/GPU time, memory/disk use, and visual/collision parity are measured. Keep transparent sorting camera-dependent. |
| Platform/build hardening | Supported compiler/toolchain and CI environment are available. | Windows Clang C++23 build and Linux build/probes pass from documented clean configurations; failures and intentional skips are reported. |

If dependency closure is still incomplete at the start of this cycle, defer the
baker and use the lane for source-loader performance and platform reliability.
Do not weaken the bake readiness gate to meet a calendar date.

### Cycle 5 — Release candidate and evidence closeout

**Goal:** establish what can be released and what remains explicitly
unsupported.

**Work**

- Run the repository-prescribed Windows test script and the Linux probe/build
  checks from clean or known-good build directories.
- Run the agreed map/vehicle/HOF/date/weather scenario matrix and retain
  revision, asset revision, logs, manifests, expected results, and captures.
- Triage all full-corpus audit findings into fixed, valid/optional, unsupported
  with evidence, or blocked. A nonzero audit is not a pass.
- Recheck README and implementation-status documents against actual runtime
  behavior.
- Close or formally defer every checklist item. Moving an item to `[o]`
  requires explicit product approval; otherwise keep it open.

**Release gate:** no unresolved P0 defect; required P1 scenarios pass; all
release claims are backed by their specified evidence; Windows and Linux
verification status is explicit; known unsupported behavior and blockers are
published. Only then may TODO.md's final completion item be resolved.

## Swarm operating model

Use parallel workers for independent, bounded cards—not for multiple agents
editing the same subsystem as an undifferentiated “audit.”

1. **One card, one owner.** Each card names the TODO anchor, success criteria,
   expected files/modules, dependencies, focused tests, runtime evidence, and
   stop condition.
2. **Respect ownership boundaries.** Prefer `physics`, `map`, `config`,
   `assets`, `render`, `scripting`, `audio`, and `app` ownership already
   reflected in the CMake graph. Keep `RenderLoop*.cpp` orchestration-focused.
3. **Isolate concurrent changes.** Use separate branches/worktrees for active
   code swarms. Assign a single integration owner for shared headers, CMake,
   TODO.md, and release documentation. Avoid concurrent edits to those files.
4. **Integrate continuously.** Merge small tested slices during a cycle; do not
   wait for a large end-of-cycle stack. After each merge, run the narrowest
   relevant probe, then the cycle gate.
5. **Evidence is a separate deliverable.** A code worker reports exact tests
   and runtime artifacts; an evidence worker verifies scenario inputs and
   captures. Never use parser/probe success as proof of in-game behavior.
6. **Preserve blockers.** A worker that lacks OMSI runtime/assets or native
   semantic evidence returns the strongest verified result and the exact
   blocker. It does not invent a fallback semantic or mark the item complete.
7. **No broad refactor during feature cycles.** Refactor only when it directly
   unblocks a card or after Cycle 5 has an approved remaining-work list. This
   limits cross-swarm merge conflicts and keeps behavior attributable.

### Standard work-card template

```text
ID / TODO anchor:
Priority:
Outcome and acceptance criteria:
Owner module / allowed file area:
Dependencies:
Focused tests and runtime evidence:
External assets or native evidence required:
Explicit stop condition / blocker:
```

## Initial sequencing decision

Start with Cycle 0, then launch Cycle 1 lanes in parallel only after ownership
and acceptance cards are agreed. Keep safe overtaking/lane changes blocked until
lane identity, overtaking-prohibition semantics, and conservative sight-line
conditions are represented and tested. Keep map baking blocked until dependency
closure and serializer readiness pass their documented gate. These are not
release-cycle shortcuts; they are correctness constraints already recorded in
TODO.md.
