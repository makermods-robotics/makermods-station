# Safety

This page covers remote teleoperation. The station daemon's safety notes are in [its own page](station.md#safety).

**The arms have no brakes.** When torque goes off, an arm falls from wherever it is. Everything below follows from
that.

## Before torque comes on

- Someone is at the arms, with a hand on the e-stop: the switch that cuts the motors' power.
- Nobody is within reach of an arm, and nothing they could hit is in the way. Two arms can reach each other.
- The arms are folded at rest. Torque is refused otherwise, and for 10 s after anyone moved an arm by hand.

`mm drive` asks the operator to type `clear`. That is a statement about the place the arms are in: ask the person
there.

## What the software does

- **Torque comes on only at rest and goes off only at rest.** Parking (`mm drive`'s last question, `mm park`,
  `mm host park`) drives each arm back to where torque came on, checks that it got there, and only then turns
  torque off. If it cannot be verified at rest, it keeps holding and says so.
- **An arm moves only while its grip is held, or A or X for the ready pose, and while it is being parked.**
  Letting go holds it. So does 0.25 s without a command, the page losing its connection, a controller that jumps
  further than a hand can, a motor fault, a joint above 70 °C, or an arm that stops following.
- **A powered arm that looks idle is not safe to approach.** After a stall of the link the arms move again by
  themselves once the link is back, for up to 15 s. Taking the headset off does not end control either. Park before
  anyone goes near.
- **Nothing kills the program that holds an arm.** Stopping the service, a restart of its other parts, or `Ctrl-C`
  leave a powered arm holding until it is parked.
- **Only paired computers can open a session,** one operator per arm at a time. A robot set up with `--view-only`
  never turns torque on.

## What it does not do

- **No collision limits.** Nothing stops an arm from hitting the table, the other arm, or a person.
- **Revoking an operator does not park.** `mm host revoke` ends that computer's sessions: an arm it was driving
  holds where it is, with torque on. Run `mm host park`. If revoke says a session could not be ended, that computer
  can still move the arm until it is: run it again. Video it was already watching goes on until it stops watching.
- **Torque that the service did not turn on.** If an arm's program was killed and started again, its motors can
  still hold the arm while the service reports torque off with motors that did not confirm it. The service cannot
  park such an arm. Do not cut its power unsupported: `mm host stop`, then `metal-arm rest --arm NAME`.
- **Shutting the robot computer down does not park either.** A shutdown or restart ends every program in the end,
  also the one holding an arm. Park first.
- **If the program holding an arm is killed** (power loss, a forced kill), the joints keep holding their last
  command and the gripper lets go. Run `metal-arm rest --arm NAME` to bring the arm to rest.
- **After a short gap in the link with the grip held,** the tool can end up a few centimetres from where the hand
  is, and a held A or X can open the gripper for a moment. Let go and grip again, and do not carry anything that
  must not be dropped.
- **Requests are not encrypted by this software.** Use it over Tailscale or another private network.

## Limits

Joints move at up to 3 rad/s and 25 rad/s² as set up by `mm host setup`. Lower them for a new arm, a new operator,
or a slow link: `mm host setup --max-velocity 1 --max-acceleration 3`. The target may lead the arm by at most 25 cm
and 1 rad; beyond that the extra is dropped and the controller buzzes.
