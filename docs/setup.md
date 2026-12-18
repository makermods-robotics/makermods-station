# Setup

Two computers: the **robot computer** next to the arms (Linux, such as a Jetson), and the **operator computer** the
headset plugs into (macOS, Windows or Linux). They reach each other over [Tailscale](https://tailscale.com); any
private network works with `mm host setup --address`.

## Robot computer

### What it needs first

- **Tailscale**, signed in.
- **[uv](https://docs.astral.sh/uv/getting-started/installation/)**, which installs the software with its own Python.
- **The arms described once** in the arm SDK's rig file, which says which CAN adapter is which arm. It is made
  after the install below, with the arms powered and plugged in:

  ```bash
  metal-arm ports                                        # the adapters and their serial numbers
  metal-arm rig set-arm left --port gs_usb:<serial>
  metal-arm rig set-arm right --port gs_usb:<serial>
  metal-arm rig show
  ```

  `metal-arm identify --assign` can find out which adapter is which arm by wiggling each gripper in front of the
  cameras. The adapters need USB permission (a udev rule) and libusb: see the
  [metal-arm-sdk README](https://github.com/makermods-robotics/metal-arm-sdk).
- **For cameras**, GStreamer with its Python bindings, which only the system's package manager installs. On Ubuntu
  and JetPack:

  ```bash
  sudo apt install python3-gi gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly
  ```

  A Jetson with a hardware H.264 encoder uses it; others encode in software, about 40% of a core per camera. Without
  the packages `mm host setup` says so and sets the robot up without cameras.

### Install and start

```bash
uv tool install "makermods-station[robot] @ git+https://github.com/makermods-robotics/makermods-station" \
  --with-executables-from metal-arm
mm host setup
```

`mm host setup` asks two kinds of question and then starts the service:

- **Which controller drives each arm.** Stand where the operator will picture themselves. The arm on their right
  takes the right controller, whatever the rig file calls it.
- **What each camera is called.** A name with `left` or `right` in it is shown on that side in the headset; any other
  name, such as `top`, is shown in the middle. Leave a camera out with an empty answer.

Every answer can also be given on the command line, which is how to set up a robot from a script:

```bash
mm host setup --arm left:right --arm right:left --camera top=1-3.2 --camera right_wrist=3-2 --camera left_wrist=3-4 --yes
```

A camera is named by its USB port (`3-2`), which stays the same while it stays plugged into that socket.
`mm host setup --help` lists the rest: `--name`, `--address`, `--max-velocity`, `--max-acceleration`, `--view-only`.

The service starts at every boot, with torque off. Torque comes on only when a paired operator confirms that the
area is clear.

The service has to keep running when nobody is logged in to the robot computer: otherwise a logout would end the
program that holds an arm. Setup turns that on (lingering). Where that needs an administrator it stops and prints
the command to run first: `sudo loginctl enable-linger $USER`.

Run `mm host setup` again whenever the arms, the cameras or the computer's address change. It stops the running
service first, so park the arms before it. Paired operators stay paired.

### Pair an operator

```bash
mm host pair
```

It prints a code and the exact command to type on the operator computer. The code works once and for five minutes.

### Look after it

```bash
mm host status            # the service, each arm, each camera
mm host clients           # the paired operator computers
mm host revoke <name>     # unpair one; an arm it is driving holds where it is
mm host park              # bring every powered arm back to rest, then torque off
mm host stop              # free the arms for other programs; it starts again at boot
mm host stop --disable    # ... and stays off until `mm host start`
mm host logs
mm host uninstall         # remove the service; the configuration and the pairings stay
```

While the service runs, it holds the arms' CAN adapters, so the SDK's own commands and other programs cannot use
them: `mm host stop` first. `stop`, `start`, `setup` and `uninstall` change nothing while an arm has torque on, or
while its torque is not known to be off: park it first.

## Operator computer

### What it needs first

- **Tailscale**, signed in to the same tailnet.
- **[uv](https://docs.astral.sh/uv/getting-started/installation/)**.
- **adb**, to reach the headset over USB: `brew install android-platform-tools` on macOS, `sudo apt install adb` on
  Ubuntu, or Google's [platform-tools](https://developer.android.com/tools/releases/platform-tools) on Windows.
- **The headset in Developer Mode**: in the Meta Horizon phone app, under the headset's settings. The first time it is
  plugged in, the headset asks whether to allow USB debugging: choose **Always allow from this computer**.

### Install and pair

```bash
uv tool install git+https://github.com/makermods-robotics/makermods-station
mm pair <robot's Tailscale name or address> <code>
mm check
```

`mm robots` lists the paired robots and `mm unpair <name>` forgets one. With several robots paired, name the one you
mean: `mm drive <name>`.

If the robot's address changes, the operator stays paired: `mm robots <name> --address <new address>`. It checks
that the computer at the new address is the same robot before it saves it.

## Try it without a robot

```bash
mm host setup --sim --no-start     # two simulated arms on this computer
mm host run                        # in one terminal; Ctrl-C stops it
mm host pair                       # in another: it prints the `mm pair ...` command to type, then `mm drive`
```

## Ports

On the robot computer's address: 8700 (front door, TCP), 8701 and up (one per arm, TCP and UDP), 8710 (camera
signalling, TCP) and 8711 (video, UDP). `mm host setup --port` moves them all. On the operator computer, 8730 on
localhost serves the headset's page.
