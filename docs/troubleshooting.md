# Troubleshooting

Start with `mm check` on the operator computer and `mm host status` on the robot computer.

## The arms jerk

The link is stalling: `mm check` shows a round trip whose slowest 1% is much longer than usual.

**On a Mac, the usual cause is AirDrop.** While its radio interface (`awdl0`) is up, macOS takes the Wi-Fi radio away
for about 100 ms, about twice a second. macOS brings the interface back within seconds of it being turned off, so
hold it down for the session in a second terminal:

```bash
sudo sh -c 'trap "ifconfig awdl0 up" EXIT; while sleep 0.25; do ifconfig awdl0 down; done'
```

`Ctrl-C` ends it and turns AirDrop back on. A wired network on the operator computer avoids the problem.

Other causes: a weak Wi-Fi signal at either end, or a Tailscale connection that is relayed instead of direct
(`tailscale status` shows `relay` for the robot). If the link cannot be made steady, lower the speed:
`mm host setup --max-velocity 1 --max-acceleration 3 --no-damping-lead` on the robot computer.

## The headset

- **`mm check` says it is not seen on USB.** Use a data cable, check that Developer Mode is on, and look inside the
  headset for the USB debugging prompt.
- **`adb` is not installed.** See [Setup](setup.md).
- **The page did not open by itself.** `mm drive` prints its address: open it in the headset's browser. Over USB it
  starts with `http://localhost:8730/`.
- **The page shows a red outline with no arm on it.** `mm drive` is not running, or has ended. Run it again and
  reload the page.
- **No camera views.** The video comes over the headset's Wi-Fi from the robot computer: the headset must be on a
  network that reaches it. `mm check` shows whether each camera is `live`.

## An arm will not power

`mm drive` names the reason the robot gives:

- **`fold the arm to rest first`**: the shoulder or elbow is more than 5° from the folded pose. Fold it by hand.
- **`outside its limits`**: usually the gripper, closed past its limit. Open it a few centimetres by hand.
- **`the arm was moved by hand N s ago`**: wait 10 s after touching an arm.
- **`another operator's session is active`**: another paired computer is driving. One operator per arm.

## On the robot computer

- **An arm shows `waiting for the arm`.** Its motors are unpowered or its adapter is unplugged. The service tries
  again every few seconds; power the arm and wait.
- **An arm shows `ended: ...` or `stopped`.** Its program is not running. Only a program that never reached its
  arm is started again by itself. Check the arm, read `mm host logs`, then `mm host start`.
- **Another program needs the arms** (the SDK's commands, a recording). `mm host stop`, and `mm host start`
  afterwards.
- **`still running: makermods-teleop-arm@...`** after `mm host stop`. That arm's program holds torque and stays
  until the arm is parked: `mm host park`, then `mm host stop` again.
- **`torque is not known to be off`.** The arm's program does not answer. `mm host status` and `mm host logs`
  show why.
- **`not every motor has confirmed torque off`.** The arm may be held where it stands by torque the service does
  not control, for example after its program was killed and started again. Do not cut its power unsupported:
  `mm host stop`, then `metal-arm rest --arm NAME` brings it to rest.
- **`` `mm host run` is running on this computer ``.** Setup does not change the configuration under a running
  `mm host run`: park the arms and stop it with Ctrl-C first.
- **The service is gone after a reboot.** Without lingering it starts only when its user logs in:
  `sudo loginctl enable-linger $USER`, then `mm host start`.
- **A camera shows `unplugged`.** It is named by USB socket: plug it back into the same one, or run `mm host setup`
  again.

## Pairing

- **`that code is not open`**: codes work once, for five minutes, and close after five wrong tries. Run
  `mm host pair` again.
- **`no robot answers`**: check that both computers are on the same tailnet (`tailscale status`) and that the
  service is running (`mm host status`).
- **`is not answering at ...` after it worked before**: the robot's address changed. On the robot computer run
  `mm host setup` again, then on the operator `mm robots <name> --address <new address>`.
- **`this computer is not paired with the robot, or was revoked`**: pair again.
