# makermods-station

A station daemon for a robot arm on a Linux computer. It reads every motor (position, velocity,
torque, temperature, faults), streams joint state and camera video, runs pre-configured
trajectories in a loop to stress-test the motors, and records new trajectories by moving the
arm by hand. Everything goes through one HTTP/WebSocket API; the `mm` CLI and the Python
`StationClient` are clients of it, so nothing needs a UI.

Supported robot: the Maker Arm (v1 and v2) through [`maker-arm-sdk`](https://github.com/makermods-robotics/maker-arm-sdk).
Other arms plug in behind `makermods_station.robots.Robot`.

## How it works

`mm-daemon` starts two processes and restarts the API if it exits:

- **Arm worker** — the only process that talks to the CAN adapter. Torque off, it reads all
  joints with the SDK's `Arm.refresh()`. During a run the SDK's 200 Hz control loop drives the
  motors while the worker feeds interpolated trajectory targets, applies the stop rules and
  writes the run log. It counts the control loop's ticks and reports the measured rate.
- **API server** (FastAPI/uvicorn, `nice +5`) — REST, the WebSocket stream, cameras. It talks to
  the worker over a Unix socket, so web or camera load cannot stall the control loop. It binds its
  HTTP port before it connects to the worker, then sends the worker a heartbeat; a run stops
  (returning to rest) when the API has been silent for `station.api_grace_s` (5 s, longer than an
  API restart), so a run never goes on with nothing able to stop it.

One daemon per station (per port): a second daemon for the same port, or a new daemon while a
worker from an earlier one is still running, refuses to start. Each start gets a fresh instance id
that the API must present to the worker before the worker takes any command or heartbeat from it,
so stations sharing a runtime directory never talk to each other's worker.

Cameras capture only while someone watches. MJPEG frames are forwarded exactly as the camera
encoded them (no decode or re-encode); each client gets the newest frame, so slow clients drop
frames instead of falling behind.

### States

| State | Meaning |
|---|---|
| `offline` | not connected, or a motor stopped answering for 0.5 s; reconnects every `station.reconnect_s` (read-only, never enables); a station that went offline from `recovery` comes back in `recovery`, or in `fault` if every motor now reports torque off |
| `idle` | connected, and every motor's own latest reply says torque off |
| `recording` | torque off, sampling a hand-guided motion |
| `running` | phases `enabling`, `approach` (slowly to the first waypoint), `playing` |
| `stopping` | returning to the pose torque came on at, then torque off |
| `fault` | torque off; a motor fault or a stop to acknowledge (`mm faults clear`) |
| `recovery` | torque on or unconfirmed outside a run: the return to rest could not be verified (the arm holds), motors did not confirm a torque off, or motors were found holding at connect |

`torque` in the status is `on`, `off` or `unknown`. It is `off` only when every motor has freshly
reported reset (disabled) mode (the v2 motors report their mode); calibration or any other mode, an
acknowledged disable, or the SDK's state alone never counts. Old firmware reports no mode: with
`robot.allow_unreported_torque` such a motor counts as off only after this session saw it acknowledge
a torque-off (never just after connecting). A motor that still reports torque on, or stops answering, after a stop or release puts the
station in `recovery`, and so does any internal error that leaves the arm possibly holding. From
`recovery`, `mm stop` retries the return to rest (when this worker's session holds the arm) and
`mm release --yes` turns torque off where the arm is; neither happens on its own.

A run starts only from the folded rest pose: shoulder_lift, elbow_flex, wrist_flex and wrist_yaw
within `robot.rest_tolerance_deg` (5°) of 0 (`robot.rest_pose_deg` overrides it; the pan and the
wrist roll cannot drop the arm and may sit anywhere). The SDK returns to the
pose torque came on at and releases torque there, so a run started from a raised pose would end by
dropping the arm from it; such a start gets 409.

A run stops by itself when its loops are done, when any joint reaches `limits.max_temp_c` (at most
70 °C; the gripper stops at the SDK's 55 °C) or has no fresh temperature, on any SDK fault, when the
SDK control loop stops ticking or has paused for more than 100 ms between iterations (even a pause
that has ended: it is latched and checked before every waypoint), when the API goes silent, when the run log cannot be written, or
when a joint stalls (commanded away from where it is, not moving, pushing, for 0.5 s; also during
the approach). It then returns to rest and confirms torque off. Every run writes `runs/<id>.csv`
(~50 Hz: per joint q, cmd, dq, tau, temp, fault; the stop reason on the last row; it stops growing at
`station.run_log_max_mb` or when free disk falls below half of `station.min_free_mb`) and
`runs/<id>.json` (summary, peaks, loop rate). No run starts with less than `station.min_free_mb` free.

A recording ends and is saved at `station.max_recording_s`; it is discarded if any joint's reading
is missing for 0.25 s (power loss), or if the station took no sample for 0.25 s (a pause), since
either would leave a jump in it.

## Install

On the computer the arm is plugged into (Python 3.10+):

```bash
git clone https://github.com/makermods-robotics/makermods-station ~/makermods-station
git clone https://github.com/makermods-robotics/maker-arm-sdk ~/maker-arm-sdk
cd ~/makermods-station
python3 -m venv .venv
.venv/bin/pip install -e ~/maker-arm-sdk -e '.[daemon,dev]'
cp station.example.yaml station.yaml          # set the adapter serial and camera paths
```

Without `--config` the daemon runs simulated motors and listens on 127.0.0.1 only. Real hardware
needs a config file with `robot.backend` set; listening beyond loopback (`station.host: 0.0.0.0`
for the LAN or tailnet) needs `station.token` or `station.token_file`.

The gs_usb adapter needs libusb and the udev rule from the SDK's README. List adapters and cameras
with `maker-arm ports`. Cameras are named by USB path (`/dev/v4l/by-path/...`), which stays the
same while a camera stays in the same port.

## Run

```bash
.venv/bin/mm-daemon --config station.yaml     # foreground; Ctrl-C brings a running arm to rest first
```

As a systemd user service:

```bash
mkdir -p ~/.config/systemd/user
cp systemd/makermods-station.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user start makermods-station      # `enable` to start it at boot
journalctl --user -u makermods-station -f
```

`robot.backend: mock` (the default) runs the daemon against simulated motors.

Stopping the daemon (Ctrl-C, `systemctl stop`) returns a running arm to rest and confirms torque off
before the worker exits. If the arm cannot get to rest it keeps holding and the stop waits, with the
API still up, until `mm stop` brings it to rest or `mm release --yes` drops it; so the unit has no
stop timeout. A second Ctrl-C (or `systemctl kill`) forces the exit: the worker exits at once and
leaves a powered arm to its motor watchdogs, and is killed if it is still running 3 s later. The
worker tells the daemon every 0.5 s, over a pipe, that it is alive and whether it may be holding the
arm; without a forced stop the daemon kills it only when those reports have stopped for 10 s (hung
or suspended) and the last one said it was not holding.

## CLI

The CLI needs only this package, not the SDK: on any computer,
`pip install git+https://github.com/makermods-robotics/makermods-station` (or `pip install -e .` in
a checkout). Point it at the station
with `--host` or `MM_HOST` (`host`, `host:port` or a URL; port 8700 by default). `MM_TOKEN` or
`--token` when the station has a token. Every command takes `--json`.

```bash
export MM_HOST=makermods-desktop.local        # or the tailnet name
mm status                                     # state, loop rate, run, last run, faults
mm watch                                      # live per-motor table
mm stream --rate 30                           # JSON lines: joints, telemetry, status
mm cameras
mm snapshot wrist -o wrist.jpg
mm run                                        # built-in default trajectory, until stopped
mm run default --loops 5 --speed 0.5 --wait   # follow it; Ctrl-C stops it
mm stop                                       # return to rest, then torque off
mm record start wave                          # torque is OFF: hold the arm
mm record stop
mm traj ls | mm traj show wave | mm traj rm wave
mm runs ls | mm runs show ID | mm runs pull ID -o run.csv
mm faults clear                               # torque must be off
mm release --yes                              # recovery: torque off where the arm is (it drops)
mm connect                                    # retry an offline robot now (--clear-faults clears motor faults)
```

## Python

```python
from makermods_station.client import StationClient

st = StationClient("makermods-desktop.local")
print(st.status()["state"])
st.run("default", loops=3, speed=0.5)
for msg in st.stream(rate=30):                # joints at 30 Hz, telemetry at 1 Hz, status on change
    if msg["type"] == "joints":
        print(msg["q"])
```

Also `.state() .stop() .record_start(name) .record_stop() .trajectories() .runs() .run_csv(id)
.cameras() .snapshot(cam) .urdf() .clear_faults() .release() .request_outcome(id) .ticket()`.
Errors raise `StationError` (`.status` is the HTTP code; 0 when the station is unreachable). When
`run()` loses its reply, the error carries `.request_id`, and `request_outcome(request_id)` says
whether the run started.

## API

Interactive reference at `/docs`. Units are radians, rad/s, N·m and °C. A request that does not
fit the present state gets **409** with the reason in `detail`; bad parameters get **422**.

| Method | Path | |
|---|---|---|
| GET | `/v1/status` | `state`, `phase`, `torque` (`on`/`off`/`unknown`), `loop_hz`, `loop_gap_max_ms`, `run`, `last_run`, `recording`, `last_recording`, `fault`, `feedback` (oldest reading, stale joints, per-motor torque), `control` (SDK loop tick age, stall), `robot` (joints, limits, `watchdog_ms`) |
| GET | `/v1/state` | per joint: `q`, `dq`, `tau`, `temp`, `cmd`, `fault`, `feedback_age_s`; 503 without a current reading |
| POST | `/v1/run` | `{"trajectory": "default", "loops": null, "speed": 1.0, "request_id": "..."}` (`loops: null` = until stopped; `request_id` optional) |
| GET | `/v1/requests/{id}` | outcome of a run or record start: `{"ok": true, "data"}` or `{"ok": false, "code", "error"}` |
| POST | `/v1/stop` | return to rest, torque off; in `recovery`, retries the return |
| POST | `/v1/release` | `{"confirm": true}`: in `recovery`, torque off where the arm is |
| POST | `/v1/record/start` | `{"name": "wave", "overwrite": false}`; idle and torque off only |
| POST | `/v1/record/stop` | saves `trajectories/<name>.json` |
| POST | `/v1/faults/clear` | torque off only |
| POST | `/v1/connect` | `{"clear_faults": false}`: connect now (offline only; read-only) |
| POST | `/v1/tickets` | a 60 s `?ticket=` for the stream, MJPEG and snapshot URLs |
| GET, DELETE | `/v1/trajectories`, `/v1/trajectories/{name}` | `default` is built in |
| GET | `/v1/runs`, `/v1/runs/{id}`, `/v1/runs/{id}.csv` | summaries and logs |
| GET | `/v1/robot/urdf`, `/v1/robot/meshes/{file}` | the model; mesh paths in the URDF are relative (`meshes/...`) |
| GET | `/v1/cameras` | configured cameras, whether streaming, measured fps and bit rate |
| GET | `/v1/cameras/{id}/mjpeg` | `multipart/x-mixed-replace`; `?fps=10` caps the rate for this client |
| GET | `/v1/cameras/{id}/snapshot.jpg` | one frame |
| WS | `/v1/stream?rate=30` | `joints` `{t, seq, q, dq, tau}` at `rate` Hz (max 100), `telemetry` `{temp, faults, loop_hz}` at 1 Hz, `status` on every change |

With a token, send `Authorization: Bearer <token>`. Where headers are not possible (an `<img>`
tag, a browser WebSocket) get a ticket from `POST /v1/tickets` and add `?ticket=` to the stream,
MJPEG or snapshot URL; the token never goes into a URL. The page at `/` takes the token in its
fragment: `http://host:8700/#token=...`.

A run or record start the worker reaches more than 8 s after the API received it is refused (408),
and so is a run whose start checks (disk, run log) take it past that point, so a request that timed
out at the API (504) never starts later; its `request_id` tells what happened. Just before torque
comes on the worker checks the deadline, the API heartbeat and the rest pose again, and an enable
in progress is cancelled when the API goes silent.

## Trajectories

`trajectories/<name>.json`: `{"name", "joints": [...], "t": [s...], "q": [[rad...]...]}`. Joints a
trajectory does not name hold their pose from the start of the run. A run enables at the measured
pose, moves to the first waypoint at `approach_speed_deg_s`, then plays at the recorded timing ×
`speed`. A trajectory loops without a transition only when its end is within 1° of its start and
that step, taken in one worker loop period, is under the speed limit; otherwise the arm moves back to the
first waypoint between loops. Runs are refused, before torque comes on, when a joint is named twice
or is not on the robot, would leave its limits by more than 10° (samples just past a limit, such as
the rest pose, are clipped to it), or would move faster than `max_joint_speed_deg_s` at the requested
speed between any two samples. Playback interpolates the clipped samples, so what is checked is
exactly what is commanded. The step from the end back to the start of a seamless loop is taken
within one worker loop period (`station.loop_hz`) at any playback speed, and is checked that way.

The built-in `default` is an 8 s multi-joint sine (10–15° amplitudes, at most 24°/s) around a
raised pose (shoulder_lift −20°, elbow_flex +25°: the tool about 10 cm above rest), with the tool
point staying above its rest height. The gripper holds.

## Safety

- **The arm has no brakes.** Torque off away from rest means it falls. Keep the motor-power
  e-stop in reach whenever a run is possible.
- **Recording turns nothing on, but torque is off:** someone must hold the arm the whole time
  and put it back at rest before stopping the recording.
- **Stop returns to rest first.** Torque goes off only after the SDK verifies the arm is back at
  the pose it was enabled at, and the station reports it off only when every motor says so. If it
  cannot (a faulted joint), the arm keeps holding and the station reports `recovery`: `mm stop`
  retries, `mm release --yes` drops it (support it first). Shutting down never releases it.
- **Loss of control drops the arm.** The Maker Arm v2 motors turn torque off when commands stop:
  J2/J3 within ~200 ms (as shipped; J1, J4-J6 after 1 s, the gripper after 0.5 s). If the worker
  is killed, hangs, or its control loop stalls, the shoulder and elbow go limp almost at once. Run
  the arm only where it can drop safely, supervised, with the motor-power e-stop in reach. The
  station reads each motor's watchdog (read-only) at connect and before every run and shows it in
  `robot.watchdog_ms`; it reports a stalled SDK control loop in `control.stalled` and stops the run.
- Faults stay until cleared (`mm faults clear`, torque off).

## Development

```bash
.venv/bin/python -m pytest -q        # simulated motors and a synthetic camera; no hardware
```

Tests cover the run state machine, stop rules, 409s, recording and playback, the WebSocket stream,
MJPEG and the client, all against the SDK's simulated motors, plus injected faults: a return to rest
that fails at shutdown, lost torque-off acknowledgements, calibration-mode replies, old firmware
without an acknowledged torque-off, a stop during enable, expired start commands and slow start
checks, loss of the API process (also during an enable, and an API that cannot bind its port), a
stalled control loop and a pause that has already ended, failures while settling a stop, a raised
start pose, feedback loss while idle, recording and in recovery, a pause while recording, a failing
run log, invalid and clipped trajectories, a silent worker that holds the arm (never killed unless
forced), overlapping stations, expired tickets and the camera reconnect and exit races.

Tested on a Maker Arm v2 on a Jetson Orin (2026-11-29): read-only idle (every motor reporting
reset mode, watchdogs read back as J1/J4-J6 1000 ms, J2/J3 200 ms, gripper 300 ms; a second daemon
for the same station refused), the default trajectory at speed 0.5 (control loop 180-197 Hz, longest
gap between iterations 23 ms), stop from the CLI, a stop on daemon shutdown, a hand-guided
recording (35 s at 83 Hz) played back at speed 0.5, and the temperature stop with the limit
lowered to 38 °C; each ended at rest with torque confirmed off.
