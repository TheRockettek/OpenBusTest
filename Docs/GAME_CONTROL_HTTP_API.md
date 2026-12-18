# Game Control HTTP API

The optional HTTP API supports repeatable local validation by selecting a map
and bus, changing selected runtime settings, applying bounded player input,
selecting an eligible player timetable trip, reading diagnostic state, and
capturing a fixed screenshot set. It is a test-control surface, not a general
remote administration API.

## Enable and connect

The server is disabled by default. Set these environment variables before
starting OpenBus:

```powershell
$env:OPENBUS_CONTROL_HTTP = "1"
$env:OPENBUS_CONTROL_HTTP_PORT = "18080"
$env:OPENBUS_CONTROL_CAPTURE_DIR = "C:\OpenBusTest\captures"
```

Scenario paths resolve from `OPENBUS_OMSI_ROOT` when set, otherwise from
OpenBus's configured default OMSI installation.

`OPENBUS_CONTROL_HTTP` accepts `1`, `true`, `yes`, or `on` (case-insensitive).
The port defaults to `0`, which asks the OS for an ephemeral port; OpenBus logs
the selected address at startup. Set a fixed port when a test client needs a
known address. Port `0` is also valid when explicitly configured.
The API is unavailable while `OPENBUS_BENCHMARK` mode is active because that
render benchmark does not run the interactive command-consumer loop.

The listener binds only to `127.0.0.1`. It does not use a token, rejects
non-loopback `Host` values and all requests carrying an `Origin` header, and
does not enable CORS. Do not expose it through a proxy, tunnel, or port forward.
Any local process that can connect to the chosen port can control the running
game. The API queues game mutations for the application thread; its HTTP
handlers do not mutate physics or rendering state directly. State telemetry is
collected on the simulation/application thread and published as a copied
snapshot; request handlers only serialize that snapshot.

The default capture root is `control-captures` under the process working
directory. A relative `OPENBUS_CONTROL_CAPTURE_DIR` is also resolved from the
working directory. Each capture job writes into its own `job-N` directory.

## Endpoints

All responses are JSON. POST bodies must use `Content-Type: application/json`;
an optional `charset` parameter is accepted. Request bodies are limited to
16 KiB.

### `GET /api/v1/health`

Returns server status and the selected port:

```json
{"status":"ready","enabled":true,"port":18080}
```

`status` is `ready` once a scenario is running. During startup it reports the
current phase, such as `menu` or `loading`.

### `GET /api/v1/state`

Returns a snapshot containing readiness and phase, selected map and bus,
selected HOF configuration, calendar and simulation time, pause and
`capture_ready` state, traffic and passenger counts, timetable catalog counts
and selected line, selected weather values, and the last reported runtime
error. It also includes `player_bus`, which is `null` when no active player bus
is present, or contains the bus world position in meters, a row-major 3×3
orientation matrix, horizontal speed and world velocity in meters per second,
and the simulation steering target angle in `steering_target_angle_radians`,
the ODE physics frozen state in `physics_frozen`, and one entry per configured
wheel with `position_meters`,
`orientation_matrix_row_major`, `steering_angle_radians`,
`rotation_angle_radians`, and `suspension_slider_travel_meters`. The matrix is
the wheel-body orientation; the bus-level steering target and measured wheel
steering/rolling angles are distinct values reported in radians because the
matrix does not include those animation angles.
`physics_frozen` is distinct from the top-level render-loop `paused` state.
Unavailable numeric values are `null`; no values are synthesized.
`main_display_powered`
is a nullable boolean for the existing `elec_busbar_main` display power gate;
it is populated only when that fixed vehicle variable is present and finite.
This does not expose arbitrary script-variable reads. `hof_configuration` is
relative to the OMSI root and is empty when no HOF is selected. Weather values
that are unavailable are `null`.
`timetable.selectable_trips` lists line/course/trip identifiers that passed
player eligibility matching for the selected map schedules and bus HOF. It is
not derived from AI route registration. Each entry contains the catalog line
name and zero-based course/trip indices. The relevant portion of the state
response may look like:

```json
{
  "timetable": {
    "selectable_trips": [{"line": "42", "course_index": 3, "trip_index": 5}]
  },
  "player_bus": null,
  "main_display_powered": null
}
```
`map_year_metadata` contains the two raw values from the map's `[years]`
section; their meaning is not verified by OpenBus, so the API does not infer a
supported date range from them.

### `POST /api/v1/scenario`

Queues a scenario selection and returns `202 Accepted` with a job ID:

```json
{
  "map": "Cotterell",
  "bus_configuration": "Vehicles/MAN_DL05/MAN_DL05.bus",
  "hof_configuration": "Vehicles/MAN_DL05/Spandau 94.hof",
  "spawn_entry_point": "Depot",
  "spawn_in_bus": true,
  "year": 2026,
  "month": 12,
  "day": 6,
  "time_seconds": 43200
}
```

`map` is a single installed map-directory name containing `global.cfg`.
`bus_configuration` is a forward-slash-separated path to an installed `.bus`
file, relative to the OMSI root. `hof_configuration` is an optional
forward-slash-separated path to an installed `.hof` file, relative to the OMSI
root; when provided, it selects that HOF for the spawned bus. The API reports
the selected path and the timetable catalog counts in state, but a non-empty
catalog still depends on the map schedules matching that HOF's stop
definitions. `spawn_entry_point` is optional.
`spawn_in_bus` defaults to `true`, entering the selected bus for automated
dashboard and view validation; set it to `false` to start on foot. The date must
be a valid calendar date, and `time_seconds` must be finite and in
`[0, 86400)`. A date outside the two raw `[years]` metadata values is not
rejected or changed; inspect `/api/v1/state` to see both the selected calendar
and the map metadata.
Unknown request fields are rejected so misspelled controls do not appear to
succeed.

The request is applied through the normal startup menu catalogs. When issued
while a map is running, OpenBus returns to the menu before loading the new
scenario. The job remains `running` through app initialization and succeeds
when the runtime publishes a ready state. If initial spawn-area tile loading
fails, the job is marked `failed` with the load error instead of remaining
`running` after the setup menu returns. A second pending scenario is rejected.
Queued runtime commands are marked failed with a cancellation message when a
scenario change supersedes them; runtime commands submitted while a scenario
change is pending are rejected. This prevents old settings from being
unexpectedly applied to the replacement scenario.

### `POST /api/v1/commands`

Queues one supported runtime command and returns `202 Accepted` with a job ID.
These commands require a loaded scenario.

Set the calendar:

```json
{"type":"set_clock","year":2026,"month":12,"day":6,"time_seconds":43200}
```

Set weather. The required precipitation type follows OMSI's `0 = clear`,
`1 = rain`, `2 = snow` convention. Optional fields may be omitted or set to
`null`.

```json
{
  "type":"set_weather",
  "precipitation_type":1,
  "precipitation_rate":0.5,
  "temperature_celsius":12,
  "absolute_humidity_grams_per_cubic_meter":8,
  "visibility_meters":10000,
  "brightness":0.7,
  "wind_direction_degrees":180,
  "wind_speed_meters_per_second":3,
  "cloud_base_above_ground_meters":900,
  "fog_top_above_ground_meters":1200,
  "sun_altitude_degrees":24
}
```

Supported weather properties are `precipitation_type`,
`precipitation_rate`, `temperature_celsius`,
`absolute_humidity_grams_per_cubic_meter`, `visibility_meters`, `brightness`,
`wind_direction_degrees`, `wind_speed_meters_per_second`,
`cloud_base_above_ground_meters`, and `fog_top_above_ground_meters`.
`sun_altitude_degrees` is an optional OpenBus control from `-90` to `90`.
Weather values are validated before they are queued. A successful job means
the transition was started on the game thread, not that the target weather has
been reached. The transition takes 30 seconds of simulation time and does not
advance while paused. Numeric values blend during the transition; precipitation
type changes at completion. Optional observations that are unknown in either
the starting or target state retain their starting value until completion.
Read `/api/v1/state` after sufficient simulation time before capturing or
asserting the target weather.

Set bounded player steering, throttle, and brake input:

```json
{"type":"set_player_controls","steering":-1.0,"throttle":0.5,"brake":0.0}
```

All three fields are required and finite. `steering` must be in `[-1, 1]`;
`throttle` and `brake` must each be in `[0, 1]`. Invalid values are rejected,
not clamped. The override persists until it is released or the player vehicle
changes. Release it to restore keyboard/mouse input:

```json
{"type":"release_player_controls"}
```

Press or release the fixed existing engine-key action:

```json
{"type":"set_player_engine_key","pressed":true}
{"type":"set_player_engine_key","pressed":false}
```

This command only controls `kw_m_enginestart`; it cannot invoke arbitrary
script actions or set script variables. Pressing while simulation is paused
fails explicitly. It is a state transition: repeating the current `pressed`
value does nothing, and changing player vehicles while pressed releases the
key from the old vehicle.

Toggle the player's fixed cockpit-key insertion/electrical-detent event:

```json
{"type":"toggle_player_cockpit_key"}
```

This invokes only the existing `cp_batterietrennschalter_toggle` event. On
vehicles that define it, the event toggles between key position 0 and the
first electrical detent; the command fails if the player vehicle does not
define the event or the simulation is paused. It does not expose arbitrary
script-event or variable access.

Select an eligible player trip using identifiers from
`timetable.selectable_trips` in `/api/v1/state`:

```json
{"type":"select_player_trip","line":"42","course_index":3,"trip_index":5}
```

The line name and course/trip indices must identify an eligible entry for the
selected map schedule and bus HOF. Missing, ambiguous, or stale selections
fail with `409`; eligibility is checked again when the command is applied on
the game thread. This path does not require the trip's route to be registered
for AI traffic.

Select a driver camera by the bus's driver-view index (`0` through `255` is
accepted by the API; the job fails if that view is unavailable):

```json
{"type":"set_driver_view","view_index":1}
```

Pause or resume simulation:

```json
{"type":"set_paused","paused":true}
```

Capture the standard view set:

```json
{"type":"capture_views"}
```

The capture contains `dashboard.png`, `three-quarter.png`, `front.png`,
`left.png`, and `right.png`; `driver-view-7.png` is included when that camera
exists. A `manifest.json` records the job ID, state snapshot, and local paths.
`capture_ready` is true only when the player bus can be captured. The command
is rejected until then; this avoids jobs remaining pending when no player bus
is available. Screenshots require the Diligent renderer to be initialized.

### `GET /api/v1/jobs?id=<job-id>`

Poll a job returned by a scenario or command request. Status is `queued`,
`running`, `succeeded`, or `failed`; `message` provides progress or the
failure reason. Jobs are retained in memory up to a bounded limit and may
eventually be evicted. A missing or evicted ID returns `404`.

Example:

```powershell
curl.exe -s "http://127.0.0.1:18080/api/v1/jobs?id=job-1"
```

## Error responses and current limits

Common status codes are `400` for malformed or invalid input, `403` for a
rejected host/origin, `404` for an unknown route or job, `409` for conflicting
scenario/runtime requests, `415` for a non-JSON POST, and `503` when the
command queue is full. A capture requested before `capture_ready` becomes true
also returns `409`; an unavailable, ambiguous, or stale player trip also
returns `409`. Oversized bodies return `413`. Errors include a JSON `error`
field.

The API does not currently expose direct ticketing, passenger boarding,
arbitrary script-variable mutation, arbitrary AI-traffic mutation, log
retrieval, or asset/build revision identifiers. State counts are diagnostics,
not proof of visual or behavioral parity. Use the screenshot validation
procedure in [SCREENSHOT_VALIDATION_PLAN.md](SCREENSHOT_VALIDATION_PLAN.md)
and the operator-assisted native capture workflow in
[OMSI_COMPARISON_HARNESS.md](OMSI_COMPARISON_HARNESS.md) alongside these
controls.
