# makermods-station

A station daemon for a robot arm on a Linux computer. It reads every motor (position, velocity,
torque, temperature, faults), streams joint state and camera video, runs pre-configured
trajectories in a loop to stress-test the motors, and records new trajectories by moving the
arm by hand. Everything goes through one HTTP/WebSocket API; the `mm` CLI and the Python
`StationClient` are clients of it, so nothing needs a UI.

Supported robot: the Maker Arm and the Maker Arm Pro through [`maker-arm-sdk`](https://github.com/makermods-robotics/maker-arm-sdk).
Other arms plug in behind `makermods_station.robots.Robot`.

## How it works

Two processes, run as two systemd user services:

- **Arm worker** (`mm-worker`) — the only process that talks to the CAN adapter. Torque off, it reads all
  joints with the SDK's `Arm.refresh()`. During a run the SDK's 200 Hz control loop drives the
  motors while the worker feeds interpolated trajectory targets, applies the stop rules and
  writes the run log. It counts the control loop's ticks and reports the measured rate.
- **API server** (`mm-api`, FastAPI/uvicorn, `nice +5`) — REST, the WebSocket stream, cameras. It
  talks to the worker over a Unix socket, so web or camera load cannot stall the control loop. It
  binds its HTTP port before it connects to the worker, then sends the worker a heartbeat every
  0.5 s. A run stops (returning to rest) when no heartbeat has arrived for `station.api_grace_s`
  (5 s, longer than an API restart), and torque never comes on without a recent one, so a run never
  goes on with nothing able to stop it.

One worker per station (per port). The running worker writes its identity (socket, a fresh
instance id, robot type, profile and backend) to `$XDG_RUNTIME_DIR/makermods-station/worker-<port>.json`.
The API takes the socket and instance from there, not from its own config, and the worker accepts
nothing from an API whose instance or robot fields differ: an API configured for simulated motors
never talks to a hardware worker.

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
| `stopping` | returning to the folded rest pose, then torque off once verified there |
| `fault` | torque off; a motor fault or a stop to acknowledge (`mm faults clear`) |
| `recovery` | torque on or unconfirmed outside a run: the arm could not be verified at rest (it holds), motors did not confirm a torque off, motors were found holding at connect, or an internal error left them possibly holding |

`torque` in the status is `on`, `off` or `unknown`. It is `off` only when every motor has freshly
reported reset (disabled) mode (the Maker Arm Pro motors report their mode); run, calibration or any other mode
bits, an acknowledged disable, or the SDK's state alone never make it off. Old firmware reports no
mode: with `robot.allow_unreported_torque` such a motor (reset-mode bits, no parameter support)
counts as off only after this session saw it acknowledge a torque-off (never just after connecting). A motor that still reports torque on, or stops answering, after a stop or release puts the
station in `recovery`, and so does any internal error that leaves the arm possibly holding. From
`recovery`, `mm stop` retries the return to rest (when this worker's session holds the arm) and
`mm release --yes` turns torque off where the arm is; neither happens on its own.

### Release policy

Torque goes off only at the folded rest pose: shoulder_lift, elbow_flex, wrist_flex and wrist_yaw at
0 (`robot.rest_pose_deg` sets another pose; the pan and the wrist roll cannot drop the arm). Every
stop (end of a run, `mm stop`, shutdown) drives the arm there, the other joints back to where torque
came on, and turns torque off only when a reading taken after the return has every rest joint
within `robot.rest_tolerance_deg` (5°). Otherwise the arm keeps holding in `recovery` until an
operator acts: `mm stop` retries the return, `mm release --yes` drops it where it is.

A run starts only from that pose (409 otherwise). It is checked on a fresh reading right before
torque comes on and before every enable frame, together with the request deadline and the API
heartbeat, and once more on the pose the SDK recorded when torque came on.

A run stops by itself when its loops are done, when any joint reaches `limits.max_temp_c` (at most
70 °C; the gripper stops at the SDK's 55 °C) or has no fresh temperature, on any SDK fault, when the
SDK control loop stops ticking or has paused for more than 100 ms between iterations (even a pause
that has ended: it is latched and checked before every waypoint), when the API goes silent, when the run log cannot be written, or
when a joint stalls (commanded away from where it is, not moving, pushing, for 0.5 s; also during
the approach). It then returns to rest as above. A waypoint is refused, and the run stops, when the
control loop has paused since the last one; that check and the submission are atomic. Every run writes `runs/<id>.csv`
(~50 Hz: per joint q, cmd, dq, tau, temp, fault; the stop reason on the last row; it stops growing at
`station.run_log_max_mb` or when free disk falls below half of `station.min_free_mb`) and
`runs/<id>.json` (summary, peaks, loop rate). No run starts with less than `station.min_free_mb` free.

A recording ends and is saved at `station.max_recording_s`; it is discarded if any joint's reading
is missing for 0.25 s (power loss), or if the station took no usable sample for 0.25 s (a pause, or
readings without a position), also when it is stopped, since either would leave a jump in it.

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

Without `--config` the station runs simulated motors and listens on 127.0.0.1 only. Real hardware
needs a config file with `robot.backend` set; listening beyond loopback (`station.host: 0.0.0.0`
for the LAN or tailnet) needs `station.token` or `station.token_file`.

The gs_usb adapter needs libusb and the udev rule from the SDK's README. List adapters and cameras
with `maker-arm ports`. Cameras are named by USB path (`/dev/v4l/by-path/...`), which stays the
same while a camera stays in the same port.

## Run

As systemd user services (`station.yaml` in the checkout):

```bash
mkdir -p ~/.config/systemd/user
cp systemd/makermods-station* ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user start makermods-station.target     # both; `enable` it to start at login
systemctl --user stop makermods-station.target      # worker first (arm to rest), then the API
systemctl --user restart makermods-station-api      # the API alone; never touches the worker
journalctl --user -u makermods-station-worker -u makermods-station-api -f
```

`systemctl --user stop makermods-station.target` can return while the worker is still bringing the
arm to rest (it shows `deactivating`). Wait until `systemctl --user is-active makermods-station-worker`
says `inactive` before cutting motor power.

The worker unit has no stop timeout, never gets SIGKILL and is never restarted automatically: a
stop waits for the arm to reach rest, and if it cannot, keeps waiting (with the API still up) until
`mm stop` brings it there or `mm release --yes` drops it. A worker that crashed stays down until
someone starts it. The API unit restarts on failure.

**Forced kill** (drops a powered arm: J2/J3 go limp ~200 ms after commands stop; support it first):
`systemctl --user kill --signal=SIGKILL makermods-station-worker`.

For development with simulated motors, `.venv/bin/mm-daemon` runs both in the foreground (Ctrl-C
stops the worker and waits for it; it never kills it). It refuses a hardware config.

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
mm release --yes                              # recovery: torque off where the arm is (it DROPS)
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
out at the API (504) never starts later; its `request_id` tells what happened. The deadline, the API
heartbeat and the rest pose are checked again before every enable frame.

## Trajectories

`trajectories/<name>.json`: `{"name", "joints": [...], "t": [s...], "q": [[rad...]...]}`. Joints a
trajectory does not name hold their pose from the start of the run. A run enables at the measured
pose, moves to the first waypoint at `approach_speed_deg_s`, then plays at the recorded timing ×
`speed`. A trajectory loops without a transition only when its end is within 1° of its start and
every command step that can straddle the wrap (one worker loop period, `station.loop_hz`, at any
playback speed) is under the speed limit; otherwise the arm moves back to the
first waypoint between loops. Runs are refused, before torque comes on, when a joint is named twice
or is not on the robot, would leave its limits by more than 10° (samples just past a limit, such as
the rest pose, are clipped to it), or would move faster than `max_joint_speed_deg_s` at the requested
speed between any two samples. Playback interpolates the clipped samples, so what is checked is
exactly what is commanded.

The built-in `default` is an 8 s multi-joint sine (10–15° amplitudes, at most 24°/s) around a
raised pose (shoulder_lift −20°, elbow_flex +25°: the tool about 10 cm above rest), with the tool
point staying above its rest height. The gripper holds.

## Safety

- **The arm has no brakes.** Torque off away from rest means it falls. Keep the motor-power
  e-stop in reach whenever a run is possible.
- **Recording turns nothing on, but torque is off:** someone must hold the arm the whole time
  and put it back at rest before stopping the recording.
- **Torque goes off only at rest.** See the release policy: if the arm cannot be verified at rest
  (a faulted joint), it keeps holding and the station reports `recovery`: `mm stop` retries,
  `mm release --yes` drops it (support it first). Shutting down never releases it elsewhere.
- **Loss of control drops the arm.** The Maker Arm Pro motors turn torque off when commands stop:
  J2/J3 within ~200 ms (as shipped; J1, J4-J6 after 1 s, the gripper after 0.5 s). If the worker
  is killed, hangs, or its control loop stalls, the shoulder and elbow go limp almost at once. Run
  the arm only where it can drop safely, supervised, with the motor-power e-stop in reach. The
  station reads each motor's watchdog (read-only) at connect and before every run and shows it in
  `robot.watchdog_ms`; it reports a stalled SDK control loop in `control.stalled` and stops the run.
- Faults stay until cleared (`mm faults clear`, torque off).

## Remote teleoperation (Metal Arm)

A leader arm on one computer drives a Metal Arm on another over UDP. `mm-teleop-host` runs at the
site and is the only process on that arm's CAN adapter; it is separate from the worker and API
above. Both computers need this package with the `teleop` extra, which installs `metal-arm-sdk`.

```bash
# site: encoders only; add --allow-motion to let the operator turn torque on
mm-teleop-host --arm arm2 --bind <tailnet address> --token-file token

# operator
export MM_HOST=<site>:8700 MM_TOKEN=...
mm teleop test --leader star:/dev/cu.usbserial-110 --seconds 60   # link numbers; never moves the arm
mm teleop drive --leader star:/dev/cu.usbserial-110               # hold Control+Option to move
mm teleop park                                                    # back to where torque came on, then torque off
mm teleop dashboard --cameras http://<site>:8710 --camera-token-file token \
  --arm left=<site>:8700,star:/dev/cu.usbserial-110 --arm right=<site>:8701,star:/dev/cu.usbserial-120   # at http://127.0.0.1:8720/
```

- **`drive` moves the arm only while the deadman is held.** Releasing it, or 0.25 s without a command, holds
  the measured pose. Torque stays on.
- **After a gap** under 1 s it moves again by itself. It follows at once if the leader is no further away than
  the arm could have followed it during the gap (0.15 rad plus 1 rad/s times the gap); otherwise it syncs to the
  leader slowly first. After a longer gap release the deadman and press it again; the arm then syncs slowly.
  Presses are numbered, so a new press counts as one even when its release was lost on the way. After torque
  comes on, the first press must follow a release.
- **Torque comes on** only near the folded rest pose, with every joint inside its limits, nobody
  having moved the arm for 10 s, and `confirm_clear`. It goes off only through `park`.
- **The dashboard has one button, or Space, to start and stop** all arms together. It also stops by itself when the page
  loses the focus, is hidden, closes or goes quiet, when a leader fails, or when an arm faults. An arm without
  `,star:...` is view only. Each arm needs its own `mm-teleop-host` on its own port.
- **A stall under 1 s is ridden out.** The arm holds after 0.25 s without a command and carries on by itself when
  commands return; the other arm keeps moving. A longer stall pauses all arms: once the link has been steady for
  0.5 s they sync slowly to where the leaders are then.
  **This also happens after a lost link of up to 15 s**: nobody may go near an arm that only looks idle. If the
  arms have not all moved together again 15 s after the first pause, control ends.
- **Speed** is capped at 1 rad/s (57°/s) and 3 rad/s² (`--max-velocity`, `--max-acceleration`). The gripper follows at
  the arm's own limit, also during the sync.
- **`--damping-lead`** commands ahead of the target to cancel the lag from motor damping (off by default).
- A motor fault, a joint above 70 °C, lost encoders, or an arm that does not follow (0.35 rad for
  0.3 s, counted across gaps it resumed from by itself, forgotten after 5 s of following well) holds
  until a new session.
- `park` and `/v1/status` list `unconfirmed_motors`: motors that did not confirm torque off. Cut their power if
  they still hold.
- SIGTERM with torque on makes the host hold and stay alive. If it is killed, joints 1-6 keep holding
  their last command and the gripper lets go: run `metal-arm rest --arm NAME`.

| Method | Path | |
|---|---|---|
| GET | `/v1/status`, `/v1/state` | host and session state; encoder readings with their age |
| POST | `/v1/teleop/sessions` | one operator at a time; gives the UDP port, session id and keys |
| DELETE | `/v1/teleop/sessions/{id}` | end the session; the arm holds |
| POST | `/v1/teleop/enable` | `{"session", "confirm_clear": true}` |
| POST | `/v1/stop` | `{"confirm_clear": true}`: return to rest, then torque off |

UDP packets are defined in `teleop/wire.py`: absolute joint targets in, encoder positions,
velocities, torques, temperatures and reading ages out, both at 100 Hz and both with a keyed MAC.

### VR leader (quest3s)

A Meta Quest 3S drives the tool instead of the joints. The headset runs a WebXR page in its own browser, so nothing
is installed on it; the page and its WebSocket are served by `mm` on the operator computer (macOS, Windows or
Linux). Over USB, with Developer Mode on and USB debugging allowed in the headset, `mm` runs
`adb reverse tcp:8730 tcp:8730` and prints the address to open in the headset's browser.

```bash
mm teleop drive --leader quest3s:right                  # the grip is the deadman; Ctrl-C ends with the arm holding
mm teleop dashboard --cameras http://<site>:8710 --camera-token-file token --arm right=<site>:8700,quest3s:right
mm teleop drive --leader quest3s:right --quest-wifi <this computer's address>   # HTTPS over Wi-Fi instead of USB
mm teleop drive --arm left=<site>:8700,quest3s:left --arm right=<site>:8701,quest3s:right \
  --cameras http://<site>:8710 --camera-token-file token                            # both arms, with the cameras
```

- **Hold the grip to move the tool with the hand**, from wherever it is when the grip goes down (a clutch: let go,
  move the hand back, grip again). Directions are the operator's: ahead is where they faced when they gripped.
- **The trigger closes the gripper.** **Hold A or X** to drive the joints to the ready pose: the
  tool 20 cm above rest and 10 cm ahead of it, looking 35° down. Letting go holds. **B or Y** ends control of every
  arm: `drive` exits and the dashboard stops.
  Torque on, start and park stay on the operator computer.
- **The site solves the joints** (`teleop/reach.py` and `teleop/ik.py`, in their own process). Each packet
  carries the hand's motion since the press; at a new press the site anchors it to the tool pose it measures, so
  the operator needs no robot model. Every deadman, hold, sync, speed and fault rule above applies unchanged.
- **The joints slow down together.** Where one joint meets the speed or acceleration limit, all slow down by the same
  factor, so the tool falls behind the hand but stays on its way. Joint targets keep the limit of each joint alone.
  The defaults suit a leader arm; a hand is faster, so start the site with more, such as `--max-velocity 3
  --max-acceleration 25 --damping-lead`. At such limits the arm also follows every stall of the link: check that the
  round trip stays even. The site smooths a hand's joint goal by about 40 ms.
- **The target may lead the arm by 25 cm and 1 rad.** Beyond that the excess is dropped, so the hand coming back
  moves the arm back at once, and the controller buzzes: the hand is too fast for the arm. The site's `--log` names
  what held the target back in its `limited` column: `distance`, `turn` or `folded`.
- **A folded arm does not swing for a sideways move.** With the wrist within 10 cm of the shoulder's axis, a few
  centimetres sideways would turn the shoulder and wrist tens of degrees against each other, so there the shoulder
  may turn about 0.1 rad: the arm stays put and the controller buzzes. Hold A for the ready pose first, or lead
  the tool up and ahead.
- **The arm holds** when the grip is released, when the page sends no frame for 0.2 s, when its WebSocket drops,
  or when the controller jumps further than a hand can between two frames. Gripping again starts a new press.
  Taking the headset off does not end control: the arms hold, and go on from a new grip.
  After a gap on the way to the site, longer than its hold time, the arm goes on from where it stands: what the hand
  did in the gap, and until the site hears a command made after it, is not made up.
- **What is already held moves nothing.** When control starts, and after a controller was out of sight for more than
  a second, the grip and A or X must be let go once before they count.
- **The page draws the arms as they stand**, side by side in front of the operator, from the layout the site sends when
  the session opens and the joints of each state packet. The outline under an arm is green while it follows, amber
  while it syncs, orange while the target is held back, and red when no arm is sent (the operator command ended, or the
  site is too old to send its layout). `media/models/<urdf name>/` holds the meshes; an arm without any is drawn as
  bars. A thumbstick click places everything in front of the operator again.
- **The page shows the cameras** of `--cameras` behind the arms, one with `left` or `right` in its name on that side.
  The video comes straight from the camera sender, which has one viewer at a time. A red frame means its picture has
  stopped. `drive` prints what the headset sends once a second.
- **The page that sends frames holds the link.** A second tab that only sits open does not take it; a page whose
  link another took says so and stays off until it is reloaded.
- **Over USB the frames stay on the cable**, on the page's WebSocket. Only the cameras' video needs the headset's Wi-Fi.
- **Over Wi-Fi the frames take a direct path when one opens.** With `pip install 'makermods-station[vr]'` (aiortc) the page offers
  a WebRTC data channel over its WebSocket, and the frames, the drawn arm and the buzz travel on it: each message
  is one packet, never resent and in no order, so a lost packet does not stall the ones behind it, and a frame
  that arrives after a newer one is dropped. No server takes part, so the headset and the computer running `mm`
  must be able to reach each other (one network), and an offer may only name the address its WebSocket came from.
  When no path opens, or it goes, the page uses its WebSocket and offers again. The page shows the path in use and
  the round trip of a frame; `drive` prints both.
- **A lost frame cannot hide a release or a stop.** Every frame also says when the grip was last let go and how often
  B or Y went down, so a release and a new grip inside lost frames is still a new press, and a short B still ends
  control, also one pressed while the page was not linked.
- **`drive` can run on the site computer**, next to `mm-teleop-host`, with `--quest-wifi <the site computer's
  address>`: the headset then talks to the site computer and no other computer is in the path.
- **A solver error on the site is a fault:** the arm holds and the session names it. A solver more than 0.1 s behind
  the hand stops the arm until it has caught up.
- Over Wi-Fi the page needs HTTPS: `--quest-wifi` makes a self-signed certificate with `openssl` in
  `~/.config/makermods-station/quest/`, which the headset's browser asks to accept once.

### Cameras during teleoperation

`python -m makermods_station.media` sends USB cameras to one browser over WebRTC as H.264, in its own
process. It runs on a Jetson with the system Python (it needs only `gi` and GStreamer). A module without
an H.264 encoder, such as the Orin Nano, encodes in software: about 40% of a core per camera.

```bash
PYTHONPATH=src /usr/bin/python3 -m makermods_station.media --bind <tailnet address> --token-file token \
  --camera top=<usb path> --camera wrist=<usb path> [--full-rate]
```

Open `http://<address>:8710/#token=<token>`; media uses UDP 8711. `--full-rate` keeps 30 fps in low
light (a darker image) and restores the camera's setting on exit. A camera that is unplugged is
shown as such and returns by itself.

The page asks the browser to hold each frame for 80 ms (`jitter buffer`, or `#jitter=<ms>` in the address)
so that a lost packet can be sent again before its frame is due. 0 asks for the shortest delay. The table
under each camera shows the delay the browser actually used and the age of the picture shown.

`systemd/makermods-station-cameras.service` runs the sender as a user service and starts it again if it
exits. Put its arguments in `~/makermods-station/cameras.env`:

```bash
MM_CAMERA_ARGS="--bind <tailnet address> --token-file /home/<user>/makermods-station/token --camera top=<usb path> --camera wrist=<usb path>"
```

```bash
mkdir -p ~/.config/systemd/user
cp systemd/makermods-station-cameras.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now makermods-station-cameras
```

## Development

```bash
.venv/bin/python -m pytest -q        # simulated motors and a synthetic camera; no hardware
```

Tests cover the run state machine, stop rules, 409s, recording and playback, the WebSocket stream,
MJPEG and the client, all against the SDK's simulated motors, plus injected faults: a return to rest
that fails, or reports success away from rest, lost torque-off acknowledgements, run, calibration
and undefined mode bits (also with the old-firmware override), a stop during enable, the arm lifted
during the start checks or inside the enable, an expired deadline or API lease inside the enable,
loss of the API process, a stalled control loop, a pause that has already ended and one that lands
between the check and the waypoint, failures while settling a stop or after connecting, feedback
loss while idle, recording and in recovery, gaps and unusable samples in a recording, a failing run
log, invalid, clipped and wrapping trajectories, an API configured for another robot or backend,
overlapping stations, a launcher that never kills its worker, expired tickets and the camera
reconnect and exit races.

Tested on a Maker Arm Pro (RS00 firmware 0.0.3.36, RS10P 0.10.0.4) on 2026-11-30 with the systemd units:
a 2-loop default run, `mm stop` mid-run, `systemctl --user stop makermods-station.target` mid-run
(ended at rest), an API restart mid-run (run continued), playback of a hand recording, and the
temperature auto-stop with a lowered limit.
