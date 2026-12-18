# Driving

## Before a session

```bash
mm check
```

```
 ok   robot          robot-1 at robot-1:8700, paired as operator-1
 ok   link           round trip 6 ms usually, 14 ms for the slowest 1%, 21 ms longest
 ok   arm left       connected, torque off, loop 100 Hz
 ok   arm right      connected, torque off, loop 100 Hz
 ok   camera top     live
 ok   headset        connected over USB
```

The **link** line matters most. The arms follow the hands at up to 3 rad/s, so a link that stalls shows up at once as
a jerk. A round trip that is steady is fine even when it is long; one that is usually short but sometimes much
longer is not. [Troubleshooting](troubleshooting.md) has the usual cause on a Mac.

Someone must be at the arms with a hand on the e-stop, the switch that cuts the motors' power, and the area around
them clear. Read [Safety](safety.md) first.

## A session

Plug the headset into the operator computer and run:

```bash
mm drive
```

1. The page opens in the headset's browser by itself.
2. `mm drive` asks you to type `clear` once someone at the arms has confirmed the area is clear. Torque then comes
   on and the arms hold at rest.
3. Put the headset on, enter the page's passthrough view and pick up the controllers.

| Control | |
|---|---|
| Hold **grip** | the arm follows that hand from wherever the hand is when the grip goes down, so you can let go, move your hand back and grip again |
| **Trigger** | closes the gripper |
| Hold **A** or **X** | drives that arm to its ready pose: the tool 20 cm above rest, 10 cm ahead, looking 35° down. Start here; letting go holds |
| **B** or **Y** | ends control of every arm |
| Click a **thumbstick** | places the drawn arms and the camera views in front of you again |

When control ends the arms hold where they are, with torque on. `mm drive` asks whether to park them: type `park`
and they move back to rest and torque goes off. `mm park` does the same later. `Ctrl-C` in the terminal ends control
like B or Y.

`mm drive --arm left` drives one arm. `mm drive --no-cameras` leaves the video out. `mm drive --seconds 600` ends
control after ten minutes.

## What the headset shows

- **The arms as they stand**, drawn side by side in front of you. The outline under an arm is green while it follows,
  yellow while it moves slowly to your hand, grey while it holds, orange while the target is held back, and red
  after a fault. A red outline with no arm on it means `mm drive` is not sending that arm.
- **The cameras**, behind the arms. One with `left` or `right` in its name is on that side. A red frame means its
  picture has stopped.
- **A buzz in a controller** means the hand is ahead of what the arm can do: it moved faster than the arm, or asked
  a folded arm to swing sideways. Slow down, or hold A or X for the ready pose first.

The frames from the controllers travel on the USB cable. The video comes over the headset's Wi-Fi, straight from
the robot computer, so the headset's network must be able to reach the robot computer for the cameras to show.

## Without the cable

```bash
mm drive --wifi <this computer's address>
```

serves the page over Wi-Fi with HTTPS instead, which needs `openssl` on the operator computer. The address is
printed for you to open in the headset's browser, which asks once to accept the certificate. The headset and the
operator computer must be on one network.

Installed with the `vr` extra, the frames take a direct path that does not stall behind a lost packet:

```bash
uv tool install "makermods-station[vr] @ git+https://github.com/makermods-robotics/makermods-station"
```
