# Reference

How control behaves, the programs behind `mm host` and `mm drive`, and their APIs. For setting up and driving, see
[setup](setup.md) and [driving](driving.md).

## The programs

| Where | Program | What it does |
|---|---|---|
| robot | `mm-teleop-host`, one per arm | The only process on that arm's CAN adapter. Streams encoders at 100 Hz, follows one operator, solves the joints for a hand pose. |
| robot | `python -m makermods_station.media` | Sends the USB cameras to one browser over WebRTC as H.264. |
| robot | front door (`mm host door`) | Pairing, and one address for every arm and the cameras. |
| operator | `mm drive` | Serves the headset's page, turns the hands' motion into commands, shows the arms and cameras in the headset. |

`mm host setup` writes a systemd user unit for each robot-side program (`makermods-teleop-door`,
`makermods-teleop-arm@<name>`, `makermods-teleop-cameras`, all wanted by `makermods-teleop.target`), so one
restarting never touches another. An arm's unit is never killed and is not started again after it held torque. Only
a host that could not start (exit status 75: the arm did not answer, or the address was not up yet) is tried again
every 5 s.

Commands and encoder readings travel by UDP straight between the operator computer and the arm's host (ports 8701,
8702, ...), keyed by the session the front door opened. Video goes from the camera sender to the headset (UDP 8711).
The front door (8700) carries only requests: pairing, opening a session, torque on, park, camera signalling.

## The front door's API

| Method | Path | |
|---|---|---|
| GET | `/.well-known/makermods/robot` | no token: `id`, `name`, `version`. An operator checks the id before it sends its token |
| POST | `/v1/pair` | no token: `{"code", "name"}` gives this computer's own `token` |
| GET | `/v1/robot` | the arms with the controller that drives each, the cameras, the speed limits |
| DELETE | `/v1/pair` | the calling computer unpairs itself, which ends the sessions it opened |
| any | `/arms/<name>/v1/...` | that arm's host, as in the next table |
| any | `/cameras/api/...` | the camera sender's signalling |

All but the first two need `Authorization: Bearer <token>`. The robot keeps a hash of each token, so its files
cannot be used to drive it. Requests are plain HTTP: run it on a private network such as Tailscale.

A request's body is sent with a `Content-Length` (at most 4 kB for an arm, 256 kB for the cameras). The door
remembers which computer opened which session, so that unpairing or revoking it ends them: its arms hold. It
serves 64 connections at once and drops the rest.

## An arm's host

| Method | Path | |
|---|---|---|
| GET | `/v1/status`, `/v1/state` | host and session state; encoder readings with their age |
| POST | `/v1/teleop/sessions` | one operator at a time; gives the UDP port, session id and keys |
| DELETE | `/v1/teleop/sessions/{id}` | end the session; the arm holds |
| POST | `/v1/teleop/enable` | `{"session", "confirm_clear": true}` |
| POST | `/v1/stop` | `{"confirm_clear": true}`: return to rest, then torque off |

UDP packets are defined in `teleop/wire.py`: absolute joint targets in, encoder positions,
velocities, torques, temperatures and reading ages out, both at 100 Hz and both with a keyed MAC.

With a leader arm, or without the service, the host can be run by hand:

```bash
# robot: encoders only; add --allow-motion to let the operator turn torque on
mm-teleop-host --arm left --bind <address> --token-file token

# operator
export MM_HOST=<robot>:8700 MM_TOKEN=...
mm teleop test --leader star:/dev/cu.usbserial-110 --seconds 60   # link numbers; never moves the arm
mm teleop drive --leader star:/dev/cu.usbserial-110               # hold Control+Option to move
mm teleop park                                                    # back to where torque came on, then torque off
mm teleop dashboard --cameras http://<robot>:8710 --camera-token-file token \
  --arm left=<robot>:8700,star:/dev/cu.usbserial-110 --arm right=<robot>:8701,star:/dev/cu.usbserial-120   # at http://127.0.0.1:8720/
mm teleop drive --arm left=<robot>:8700,quest3s:left --arm right=<robot>:8701,quest3s:right \
  --cameras http://<robot>:8710 --camera-token-file token         # a headset, without pairing
```

Both computers then need the `robot` extra, which installs `metal-arm-sdk`.

## How control behaves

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
- **Speed**: `mm-teleop-host` by itself caps the joints at 1 rad/s (57°/s) and 3 rad/s² (`--max-velocity`,
  `--max-acceleration`), which suits a leader arm. The gripper follows at the arm's own limit, also during the sync.
- **`--damping-lead`** commands ahead of the target to cancel the lag from motor damping (off unless given).
- A motor fault, a joint above 70 °C, lost encoders, or an arm that does not follow (0.35 rad for
  0.3 s, counted across gaps it resumed from by itself, forgotten after 5 s of following well) holds
  until a new session.
- `park` and `/v1/status` list `unconfirmed_motors`: motors that did not confirm torque off. Cut their power if
  they still hold.
- SIGTERM with torque on makes the host hold and stay alive. If it is killed, joints 1-6 keep holding
  their last command and the gripper lets go: run `metal-arm rest --arm NAME`.

## With a headset

- **Hold the grip to move the tool with the hand**, from wherever it is when the grip goes down (a clutch: let go,
  move the hand back, grip again). Directions are the operator's: ahead is where they faced when they gripped.
- **The trigger closes the gripper.** **Hold A or X** to drive the joints to the ready pose: the
  tool 20 cm above rest and 10 cm ahead of it, looking 35° down. Letting go holds. **B or Y** ends control of every
  arm: `drive` exits and the dashboard stops.
  Torque on, start and park stay on the operator computer.
- **The robot computer solves the joints** (`teleop/reach.py` and `teleop/ik.py`, in their own process). Each packet
  carries the hand's motion since the press; at a new press the robot computer anchors it to the tool pose it measures, so
  the operator needs no robot model. Every deadman, hold, sync, speed and fault rule above applies unchanged.
- **The joints slow down together.** Where one joint meets the speed or acceleration limit, all slow down by the same
  factor, so the tool falls behind the hand but stays on its way. Joint targets keep the limit of each joint alone.
  A hand is faster than a leader arm, so `mm host setup` starts the hosts with 3 rad/s, 25 rad/s² and the damping
  lead (`--max-velocity`, `--max-acceleration`, `--no-damping-lead`). At such limits the arm also follows every
  stall of the link: `mm check` shows whether the round trip stays even. The host smooths a hand's joint goal by
  about 40 ms.
- **The target may lead the arm by 25 cm and 1 rad.** Beyond that the excess is dropped, so the hand coming back
  moves the arm back at once, and the controller buzzes: the hand is too fast for the arm. The host's `--log` names
  what held the target back in its `limited` column: `distance`, `turn` or `folded`.
- **A folded arm does not swing for a sideways move.** With the wrist within 10 cm of the shoulder's axis, a few
  centimetres sideways would turn the shoulder and wrist tens of degrees against each other, so there the shoulder
  may turn about 0.1 rad: the arm stays put and the controller buzzes. Hold A for the ready pose first, or lead
  the tool up and ahead.
- **The arm holds** when the grip is released, when the page sends no frame for 0.2 s, when its WebSocket drops,
  or when the controller jumps further than a hand can between two frames. Gripping again starts a new press.
  Taking the headset off does not end control: the arms hold, and go on from a new grip.
  After a gap on the way to the robot computer, longer than its hold time, the arm goes on from where it stands: what the hand
  did in the gap, and until the robot computer hears a command made after it, is not made up.
- **What is already held moves nothing.** When control starts, and after a controller was out of sight for more than
  a second, the grip and A or X must be let go once before they count.
- **The page draws the arms as they stand**, side by side in front of the operator, from the layout the robot computer sends when
  the session opens and the joints of each state packet. The outline under an arm is green while it follows, amber
  while it syncs, orange while the target is held back, and red when no arm is sent (the operator command ended, or the
  robot computer is too old to send its layout). `media/models/<urdf name>/` holds the meshes; an arm without any is drawn as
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
- **`drive` can run on the robot computer**, next to `mm-teleop-host`, with `--quest-wifi <the robot computer's
  address>`: the headset then talks to the robot computer and no other computer is in the path.
- **A solver error on the robot computer is a fault:** the arm holds and the session names it. A solver more than 0.1 s behind
  the hand stops the arm until it has caught up.
- Over Wi-Fi the page needs HTTPS: `--quest-wifi` makes a self-signed certificate with `openssl` in
  `~/.config/makermods-station/quest/`, which the headset's browser asks to accept once.

## The camera sender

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

`mm host setup` runs it as `makermods-teleop-cameras`. To run it by hand as a service,
`systemd/makermods-station-cameras.service` takes its arguments from `~/makermods-station/cameras.env`:

```bash
MM_CAMERA_ARGS="--bind <tailnet address> --token-file /home/<user>/makermods-station/token --camera top=<usb path> --camera wrist=<usb path>"
```

```bash
mkdir -p ~/.config/systemd/user
cp systemd/makermods-station-cameras.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now makermods-station-cameras
```
