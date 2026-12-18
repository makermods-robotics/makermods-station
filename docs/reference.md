# Reference

The programs behind `mm host` and `mm drive`, their APIs, and the rules control follows. To set up and drive, see
[Setup](setup.md) and [Driving](driving.md).

## The programs

| Where | Program | What it does |
|---|---|---|
| robot | `mm-teleop-host`, one per arm | The only process on that arm's CAN adapter. Streams encoders at 100 Hz, follows one operator, solves the joints for a hand pose. Called the arm's host below. |
| robot | `python -m makermods_station.media` | The camera sender: sends the USB cameras to one browser over WebRTC as H.264. |
| robot | front door (`mm host door`) | Pairing, and one address for every arm and the cameras. |
| operator | `mm drive` | Serves the headset's page, turns the hands' motion into commands, shows the arms and cameras in the headset. |

`mm host setup` writes a systemd user unit for each robot-side program (`makermods-teleop-door`,
`makermods-teleop-arm@<name>`, `makermods-teleop-cameras`, all wanted by `makermods-teleop.target`), so one
restarting never touches another. An arm's unit is never killed. It is started again only after exit status 75,
every 5 s: a host exits with 75 when the arm did not answer or its address was not up yet, so torque never came on.

Commands and encoder readings travel by UDP straight between the operator computer and the arm's host (ports 8701,
8702, ...), keyed by the session the front door opened. Video goes from the camera sender to the headset (UDP 8711).
The front door (8700) carries only requests: pairing, opening a session, torque on, park, camera signalling.

Each computer keeps its files under `~/.config/makermods-station` (`$MM_CONFIG_DIR` moves it): the robot's
configuration, identity and paired computers in `robot/`, and the operator's paired robots in `robots.json`.

## The front door's API

| Method | Path | |
|---|---|---|
| GET | `/.well-known/makermods/robot` | no token: `service`, `id`, `name`, `version`. An operator checks the id before it sends its token |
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

UDP packets are defined in `teleop/wire.py`. In: joint targets from a leader arm, or the hand's motion since the
grip was pressed from a headset. Out: encoder positions, velocities, torques, temperatures and reading ages. Both
directions run at 100 Hz, and every packet carries a keyed MAC.

## How control behaves

The deadman is the grip of a headset controller, or Control+Option on the keyboard with a leader arm.

- **Torque comes on** only near the folded rest pose, with every joint inside its limits, nobody having moved the
  arm for 10 s, and `confirm_clear`. It goes off only through a park, which drives the arm back to where torque
  came on and checks that it got there.
- **The arm moves only while the deadman is held.** Releasing it, or 0.25 s without a command, holds the measured
  pose. Torque stays on.
- **After a gap under 1 s the arm moves again by itself.** It follows at once if the leader is no further away than
  the arm could have followed it during the gap (0.15 rad plus the speed limit times the gap); otherwise it syncs
  to the leader slowly first. After a longer gap, release the deadman and press it again; the arm then syncs
  slowly. Presses are numbered, so a new press counts as one even when its release was lost on the way. After
  torque comes on, the first press must follow a release.
- **A stall of the link under 1 s is ridden out.** The arm holds and carries on by itself when commands return;
  another arm keeps moving. A longer stall pauses all arms: once the link has been steady for
  0.5 s they sync slowly to where the leaders are then. **This also happens after a lost link of up to 15 s**:
  nobody may go near an arm that only looks idle. If the arms have not all moved together again 15 s after the
  first pause, control ends.
- **A fault holds the arm until a new session:** a motor fault, a joint above 70 °C, lost encoders, or an arm that
  does not follow (0.35 rad for 0.3 s, counted across gaps it resumed from by itself, forgotten after 5 s of
  following well).
- **Speed.** `mm host setup` starts the hosts with 3 rad/s, 25 rad/s² and the damping lead, which commands ahead
  of the target to cancel the lag from motor damping (`--max-velocity`, `--max-acceleration`,
  `--no-damping-lead`). At such limits the arm also follows every stall of the link: `mm check` shows whether the
  round trip stays even. The gripper follows at the arm's own limit, also during a sync.
- **A host told to exit with torque on holds and stays alive.** If it is killed, joints 1-6 keep holding their
  last command and the gripper lets go: see [Safety](safety.md).
- **`unconfirmed_motors`** in `/v1/status` and in a park's answer lists motors that did not confirm torque off.
  Such an arm may still be held: see [Safety](safety.md).

## With a headset

[Driving](driving.md) has the controls and what the page shows. Underneath:

- **The arm's host solves the joints** (`teleop/reach.py` and `teleop/ik.py`, in their own process). Each packet
  carries the hand's motion since the press; at a new press the host anchors it to the tool pose it measures, so
  the operator computer needs no robot model. Directions are the operator's: ahead is where they faced when they
  gripped. The host smooths a hand's joint goal by about 40 ms.
- **The joints slow down together.** Where one joint meets the speed or acceleration limit, all slow down by the
  same factor, so the tool falls behind the hand but stays on its way.
- **The target may lead the arm by 25 cm and 1 rad.** Beyond that the excess is dropped, so the hand coming back
  moves the arm back at once, and the controller buzzes. The host's `--log` names what held the target back in its
  `limited` column: `distance`, `turn` or `folded`.
- **A folded arm does not swing for a sideways move.** With the wrist within 10 cm of the shoulder's axis, a few
  centimetres sideways would turn the shoulder and wrist tens of degrees against each other, so there the shoulder
  may turn about 0.1 rad: the arm stays put and the controller buzzes.
- **The arm holds** when the grip is released, when the page sends no frame for 0.2 s, when its WebSocket drops,
  or when the controller jumps further than a hand can between two frames. Gripping again starts a new press.
  After a gap longer than the hold time the arm goes on from where it stands: what the hand did during the gap is
  not replayed.
- **What is already held moves nothing.** When control starts, and after a controller was out of sight for more
  than a second, the grip and A or X must be let go once before they count.
- **A lost frame cannot hide a release or a stop.** Every frame also says when the grip was last let go and how
  often B or Y went down, so a release and a new grip inside lost frames is still a new press, and a short B still
  ends control, also one pressed while the page was not linked.
- **A solver error is a fault:** the arm holds and the session names it. A solver more than 0.1 s behind the hand
  stops the arm until it has caught up.
- **The page that sends frames holds the link.** A second tab that only sits open does not take it; a page whose
  link another took says so and stays off until it is reloaded.
- **The page draws each arm** from the layout its host sends when the session opens and the joints of each state
  packet. `media/models/<urdf name>/` holds the meshes; an arm without any is drawn as bars.
- **Over USB the frames stay on the cable**, on the page's WebSocket. Only the cameras' video needs the headset's
  Wi-Fi.
- **Over Wi-Fi** (`mm drive --wifi <this computer's address>`) the page needs HTTPS: a self-signed certificate is
  made with `openssl` in `~/.config/makermods-station/quest/`, which the headset's browser asks to accept once.
  With the `vr` extra (aiortc) the page also offers a WebRTC data channel over its WebSocket, and the frames, the
  drawn arm and the buzz travel on it: each message is one packet, never resent and in no order, so a lost packet
  does not stall the ones behind it, and a frame that arrives after a newer one is dropped. No server takes part,
  so the headset and the operator computer must be on one network. When no such path opens, or it goes, the page
  uses its WebSocket and offers again. The page shows the path in use and the round trip of a frame.

## The camera sender

`python -m makermods_station.media` runs in its own process and needs only GStreamer and its Python bindings, so
`mm host setup` runs it with the system's Python as `makermods-teleop-cameras`. A Jetson module without a hardware
H.264 encoder encodes in software, about 40% of a core per camera. It has one viewer at a time. A camera that is
unplugged is shown as such and returns by itself.

| Option | |
|---|---|
| `--bind ADDR`, `--port` | address and TCP port of the page and signalling (default port 8710) |
| `--media-port` | UDP port of the video (default: the port above plus one) |
| `--token-file FILE` | a token of at least 16 characters |
| `--camera NAME=USB_PORT` | one camera, by the USB port it is plugged into, such as `top=1-2.3`; repeat |
| `--bitrate`, `--min-bitrate` | highest and lowest video rate per camera in Mbit/s (defaults 1.3 and 0.3) |
| `--max-total` | cap for all cameras together in Mbit/s (default 5): lower it on a weak link |
| `--full-rate` | keeps 30 fps in low light, with a darker image; the camera's own setting is restored on exit |

The viewer asks the browser to hold each frame for 80 ms (`#jitter=<ms>` in the address changes it) so that a lost
packet can be sent again before its frame is due. 0 asks for the shortest delay.

## Without pairing

The programs can also be run by hand with a shared token file. This is how a leader arm and the browser dashboard
are used, and it needs the `robot` extra on both computers.

```bash
# robot computer: one host per arm. Without --allow-motion an operator can never turn torque on
mm-teleop-host --arm left --bind <address> --port 8700 --token-file token --allow-motion
mm-teleop-host --arm right --bind <address> --port 8701 --token-file token --allow-motion
/usr/bin/python3 -m makermods_station.media --bind <address> --token-file token --camera top=<USB port>

# operator computer
export MM_HOST=<robot>:8700 MM_TOKEN=<the token>
mm teleop test --leader star:<serial port> --seconds 60     # link numbers; never moves the arm
mm teleop drive --leader star:<serial port>                 # hold Control+Option to move (macOS)
mm teleop park                                              # back to where torque came on, then torque off
mm teleop dashboard --cameras http://<robot>:8710 --camera-token-file token \
  --arm left=<robot>:8700,star:<serial port> --arm right=<robot>:8701,star:<serial port>
mm teleop drive --cameras http://<robot>:8710 --camera-token-file token \
  --arm left=<robot>:8700,quest3s:left --arm right=<robot>:8701,quest3s:right
```

- The host's token has at least 24 characters. By itself `mm-teleop-host` caps the joints at 1 rad/s and 3 rad/s²
  without the damping lead, which suits a leader arm (`--max-velocity`, `--max-acceleration`, `--damping-lead`).
- **The dashboard** is at `http://127.0.0.1:8720/` and has one button, or Space, to start and stop all arms
  together. It also stops by itself when the page loses the focus, is hidden, closes or goes quiet, when a leader
  fails, or when an arm faults. An arm without a leader is view only.
- **`mm teleop drive` with `quest3s` leaders** serves the same headset page as `mm drive`. `--quest-wifi ADDRESS`
  serves it over Wi-Fi. It can also run on the robot computer, next to the hosts, with the robot computer's
  address: the headset then talks to the robot computer and no other computer is in the path.
- **The camera sender's own page** is at `http://<address>:8710/#token=<token>`. The table under each camera shows
  the delay the browser used and the age of the picture shown.
