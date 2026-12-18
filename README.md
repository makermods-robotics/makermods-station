# makermods-station

Software for MakerMods robot arms on a Linux computer next to the arm:

- **Remote teleoperation.** Drive one or two Metal Arms from anywhere with a Meta Quest 3S. Nothing is installed on
  the headset, and the operator computer can be macOS, Windows or Linux. This page gets you driving.
- **A station daemon** for the Maker Arm: joint state, cameras, trajectory runs and recordings over one HTTP API.
  See [docs/station.md](docs/station.md).

## Remote teleoperation

```
 operator computer                                  robot computer
 ┌───────────────────────┐   Tailscale            ┌──────────────────────────────┐
 │ mm drive              │── requests ──────────► │ front door      :8700        │
 │                       │◄─ commands, encoders ─►│ one host per arm :8701, ...  │── CAN ── arms
 └──────────▲────────────┘   (UDP, 100 Hz)        │ cameras         :8710        │── USB ── cameras
            │ USB                                 └──────────────┬───────────────┘
      Meta Quest 3S ◄──────────────── video (Wi-Fi) ─────────────┘
```

The robot computer runs a small service that starts by itself at boot, with torque off. An operator computer pairs
with it once, using a one-time code, and gets a key of its own that the robot can list and revoke. After that the
operator needs one command.

### Robot computer, once

```bash
uv tool install "makermods-station[robot] @ git+https://github.com/makermods-robotics/makermods-station" \
  --with-executables-from metal-arm
metal-arm rig init --detect    # writes the rig file: which CAN adapter is which arm
mm host setup                  # asks which controller drives each arm and what each camera is called, then starts
mm host pair                   # prints a one-time code
```

### Operator computer, once

```bash
uv tool install git+https://github.com/makermods-robotics/makermods-station
mm pair <robot's Tailscale name or address> <code>
mm check          # the path to the robot, its arms and cameras, the headset
```

### Every time

Plug the headset into the operator computer and run:

```bash
mm drive
```

It asks you to confirm that the area around the arms is clear, turns torque on, and opens the page in the headset.

| Control | |
|---|---|
| Hold **grip** | the arm follows that hand; let go and it holds |
| **Trigger** | closes the gripper |
| Hold **A** or **X** | the arm moves to its ready pose |
| **B** or **Y** | ends control of every arm; `mm drive` then offers to park the arms that have torque on |

Both computers need [Tailscale](https://tailscale.com) (or another private network) and
[uv](https://docs.astral.sh/uv/). The steps that depend on the computer, such as USB permission for the arm adapters
and Developer Mode on the headset, are in [docs/setup.md](docs/setup.md).

## Documentation

| | |
|---|---|
| [Setup](docs/setup.md) | both computers from scratch, pairing, looking after the service |
| [Driving](docs/driving.md) | `mm check`, `mm drive`, what the headset shows, ending a session |
| [Safety](docs/safety.md) | read this before torque comes on in teleoperation: the arms have no brakes |
| [Troubleshooting](docs/troubleshooting.md) | jerky motion, a headset that is not found, an arm that will not power |
| [Reference](docs/reference.md) | the programs and their APIs, how control behaves, leader arms |
| [Station daemon](docs/station.md) | the Maker Arm daemon, its CLI, Python client, API and safety notes |

## Development

```bash
git clone https://github.com/makermods-robotics/maker-arm-sdk      # the daemon's arm SDK, installed from a checkout
git clone https://github.com/makermods-robotics/makermods-station && cd makermods-station
python3 -m venv .venv && .venv/bin/pip install -e ../maker-arm-sdk -e '.[robot,daemon,vr,dev]'
.venv/bin/python -m pytest -q        # simulated motors and a synthetic camera; no hardware
.venv/bin/mm host setup --sim --no-start && .venv/bin/mm host run   # the robot side here, with simulated arms
```
