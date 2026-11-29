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
  the worker over a Unix socket, so web or camera load cannot stall the control loop and an API
  crash does not touch the arm.

Cameras capture only while someone watches. MJPEG frames are forwarded exactly as the camera
encoded them (no decode or re-encode); each client gets the newest frame, so slow clients drop
frames instead of falling behind.

### States

| State | Meaning |
|---|---|
| `offline` | not connected to the robot (`mm connect` retries) |
| `idle` | connected, torque off |
| `recording` | torque off, sampling a hand-guided motion |
| `running` | phases `enabling`, `approach` (slowly to the first waypoint), `playing` |
| `stopping` | returning to the pose torque came on at, then torque off |
| `fault` | a fault to clear, or torque still on because the return to rest could not be verified |

A run stops by itself when its loops are done, when any joint reaches `limits.max_temp_c`
(70 °C; the gripper keeps the SDK's 55 °C), on any SDK fault, or when a joint stalls (commanded
away from where it is, not moving, pushing, for 0.5 s). It then returns to rest and turns torque
off. Every run writes `runs/<id>.csv` (~50 Hz: per joint q, cmd, dq, tau, temp, fault; the stop
reason on the last row) and `runs/<id>.json` (summary, peaks, loop rate).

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
mm release --yes                              # torque off where the arm is (it drops)
mm connect                                    # retry an offline robot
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
.cameras() .snapshot(cam) .urdf() .clear_faults() .release()`. Errors raise `StationError`
(`.status` is the HTTP code; 0 when the station is unreachable).

## API

Interactive reference at `/docs`. Units are radians, rad/s, N·m and °C. A request that does not
fit the present state gets **409** with the reason in `detail`; bad parameters get **422**.

| Method | Path | |
|---|---|---|
| GET | `/v1/status` | `state`, `phase`, `torque`, `loop_hz`, `loop_gap_max_ms`, `run` (id, trajectory, loop, loops, speed), `last_run`, `recording`, `fault`, `robot` (joint names, limits) |
| GET | `/v1/state` | per joint: `q`, `dq`, `tau`, `temp`, `cmd`, `fault` |
| POST | `/v1/run` | `{"trajectory": "default", "loops": null, "speed": 1.0}` (`loops: null` = until stopped) |
| POST | `/v1/stop` | return to rest, torque off; in `fault` with torque on, retries the return |
| POST | `/v1/release` | `{"confirm": true}`: torque off where the arm is, after a failed return |
| POST | `/v1/record/start` | `{"name": "wave", "overwrite": false}`; idle and torque off only |
| POST | `/v1/record/stop` | saves `trajectories/<name>.json` |
| POST | `/v1/faults/clear` | torque off only |
| POST | `/v1/connect` | retry connecting (offline only) |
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

## Trajectories

`trajectories/<name>.json`: `{"name", "joints": [...], "t": [s...], "q": [[rad...]...]}`. Joints a
trajectory does not name hold their pose from the start of the run. A run enables at the measured
pose, moves to the first waypoint at `approach_speed_deg_s`, then plays at the recorded timing ×
`speed`. A trajectory loops without a transition only when its end is within 1° of its start and
that step, taken in one sample period, is under the speed limit; otherwise the arm moves back to the
first waypoint between loops. Runs are refused, before torque comes on, when a joint is named twice
or is not on the robot, would leave its limits by more than 10° (samples just past a limit, such as
the rest pose, are clipped to it), or would move faster than `max_joint_speed_deg_s` at the requested
speed between any two samples.

The built-in `default` is an 8 s multi-joint sine (10–15° amplitudes, at most 24°/s) around a
raised pose (shoulder_lift −20°, elbow_flex +25°: the tool about 10 cm above rest), with the tool
point staying above its rest height. The gripper holds.

## Safety

- **The arm has no brakes.** Torque off away from rest means it falls. Keep the motor-power
  e-stop in reach whenever a run is possible.
- **Recording turns nothing on, but torque is off:** someone must hold the arm the whole time
  and put it back at rest before stopping the recording.
- **Stop returns to rest first.** Torque goes off only after the SDK verifies the arm is back at
  the pose it was enabled at. If it cannot (a faulted joint), the arm keeps holding and the
  station reports `fault`: `mm stop` retries, `mm release --yes` drops it (support it first).
- **Watchdogs:** the Maker Arm v2 motors drop torque when commands stop (J2/J3 after 200 ms).
  The control loop lives in the worker process, separate from the web server; stopping the
  daemon returns a running arm to rest before exiting.
- Faults stay until cleared (`mm faults clear`, torque off).

## Development

```bash
.venv/bin/python -m pytest -q        # simulated motors and a synthetic camera; no hardware
```

Tests cover the run state machine, stop rules, 409s, recording and playback, the WebSocket stream,
MJPEG and the client, all against the SDK's simulated motors.

Tested on a Maker Arm v2 on a Jetson Orin (2026-11-29): read-only idle, the default trajectory at
speed 0.5, stop from the CLI, the temperature stop (limit lowered for the test), a stop on daemon
shutdown, and recording plus playback.
