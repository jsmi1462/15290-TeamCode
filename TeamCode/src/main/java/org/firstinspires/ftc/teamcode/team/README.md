# Team 15290 robot code

Every OpMode is meant to be read **top to bottom in one file**. If you want to know how something works,
it is in the class you are looking at, not hidden in a helper somewhere else.

## The files

| File | What it is | Driver Station name |
|---|---|---|
| `DriveMode.java` | The TeleOp the drivers use in matches. Driving, snap turn, shooter, intake, windmill, bar. | DriveMode |
| `AutoUp.java` | Autonomous: run the shooter, feed each ball when the flywheel is READY, then drive away. Everything it needs is in this one file. | Autonomous Up |
| `AutoDown.java` | Autonomous: drive only. Still uses `BaseAuto` (not cleaned up yet). | Autonomous Down |
| `BaseAuto.java` | Old shared drive code. Only `AutoDown` uses it. | (none) |
| `TestBar.java` | Test for the bar servo: dpad up / right / left = 0.0 / 0.5 / 1.0. | TestBar |

## Changing numbers

`DriveMode` and `AutoUp` each have a **CONFIG** section at the top. Those numbers are `@Config`, so you can
change them live in FTC Dashboard: http://192.168.43.1:8080/dash (on the robot's Wi-Fi), Configuration tab.
**Dashboard changes are not saved.** When you find a good number, copy it into the code.

## Shooter: how the PIDF works (DriveMode)

Two motors (`shooter1`, `shooter2`) turn **one** flywheel through miter gears.

We used to use the SDK's built-in `setVelocity()`. That runs a separate speed controller inside each motor.
Both motors measure the same flywheel, but their encoders never read exactly alike, so the two controllers
fought each other and the speeds flickered back and forth. Now `DriveMode` runs **one** PIDF in the loop:

1. Measure the flywheel speed once (average of both encoders).
2. Work out one power with F, P, I and D.
3. Give **both** motors that same power.

Look for `*** SHOOTER PIDF ***` in `DriveMode.java`. The whole controller is there.

| Term | What it does | Starting value |
|---|---|---|
| F | The power we expect a speed needs. Full power gave **1860 ticks/sec** (measured 2026-12-01), so F = 1 / 1860. | 0.000538 |
| P | Extra power when we are off. 0.0005 means 100 ticks/sec slow adds 0.05 power. | 0.0005 |
| I | Fixes a small error that won't go away. Only adds up within `SHOOTER_I_ZONE` of the target, so it can't build up during spin-up and overshoot. | 0 |
| D | Resists fast changes. The speed reading is jumpy, so leave it at 0. | 0 |

**Tuning order** (Dashboard changes apply right away):
1. Set P, I and D to 0. Pick a target. Change F until the speed settles just **under** the target.
2. Raise P until it reaches the target quickly without much overshoot.
3. Only if it stays a little short for good, add a very small I (around 0.0001).

Things that are normal:
- The actual speed never sits exactly on numbers like 783. The speed reading comes in steps, so it bounces
  between neighbors. "READY" allows ±50.
- Power never goes below 0, so an overshoot comes back down slowly (the flywheel coasts).
- `SHOOTER_MAX_TPS` is 1750, a little under the 1860 top speed, so every setting from 0.2 to 1.0 is reachable.

`AutoUp` now runs the same hand-written PIDF loop (its own copy of the numbers, in its CONFIG section). The intake and transfer (`windmill` motor) feed in short pulses. A pulse starts only after the flywheel has stayed within `FEED_START_TPS` of the target for `SETTLE_SECONDS`. When a pulse starts, the shooter gets `FEED_BOOST` extra power for `FEED_BOOST_SECONDS`, so it is ready for the ball hitting it (the PID alone only reacts after the flywheel has slowed down).

`DriveMode` has the same auto-feed: driver 2 holds **right bumper**. It has its own copy of the feed numbers in its CONFIG section. A, left bumper and dpad down still work by hand.

## Known problems (as of 2026-12-01)

- **TeleOp drifts left** while driving forward. The sticks read 0.00 at rest, so it is not stick drift.
  Next step: drive straight forward and compare the four **Wheel speed** lines in telemetry. If one diagonal
  pair (FL + BR or FR + BL) is slower, check that pair's motors, gearboxes, set screws and wheels.
  `DRIVE_USE_ENCODERS` (in `DriveMode` CONFIG) makes each wheel hold its own speed. Turn it on only after
  all four wheel speeds read positive while driving forward.
- **Bar servo goes up but never comes back.** It is an Axon, probably programmed in continuous-rotation mode,
  where 0.5 means stop and every number below 0.5 spins the same way. Check with `TestBar`. Fix it with the
  Axon programmer (set it to Servo mode), not in code.

## Before each competition

Tag the version that works: `git tag comp-<event>`. Try new things on a branch.
