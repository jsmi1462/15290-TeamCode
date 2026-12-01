# CLAUDE.md: notes for AI agents working on this repo

FTC robot code for team 15290 (2026-27 season). The team's code is in
`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/team/`. Everything else is the FTC SDK; leave it alone.
Read `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/team/README.md` for the current files, the
shooter PIDF and the known problems.

## Who reads this code

The code is maintained by a teacher and read and edited by **high school students**. The students look for
behavior **inside the class they are reading**. That matters more than normal software design here.

## Rules (from the teacher; follow them)

1. **What happens in a class stays in that class.** Don't create helper classes, wrappers, shared base classes
   or a central config file. Duplicating code between OpModes is fine. Each OpMode keeps its tunable numbers in
   its own `@Config` CONFIG section at the top.
2. **Use the SDK directly.** Don't wrap SDK methods. The repo once had a `ShooterFlywheel` wrapper whose PIDF
   methods were empty stubs, so the PIDF numbers never reached the motors. The one exception is the
   `DriveMode` shooter PIDF, which is hand-written on purpose (see the README for why).
3. **Less fancy, not more.** For a bug, diagnose first: compare against the last version that worked in git
   history, and compare TeleOp against the autos. Explain the cause and propose the smallest fix before writing
   any new feature. Don't add deadzones, heading hold or other features to "fix" something you haven't diagnosed.
4. **Never remove telemetry** the drivers rely on (for example, shooter target and actual speed).
5. **Ask before big changes.** The teacher likes to talk it through first.
6. **No Limelight, no Pedro Pathing.** Both were removed and won't be used. Don't add them back.
7. Comments should be plain English a student can follow. Mark key spots clearly
   (for example, `*** SHOOTER PIDF ***`).

## Robot facts (measured on the real robot; don't assume the textbook)

- **Hardware names** (Robot Configuration): `frontLeft`, `frontRight`, `backLeft`, `backRight`, `shooter1`,
  `shooter2`, `intake`, `windmill`, `pinpoint` (goBILDA Pinpoint), `barServo`.
- **Drive:** the left motors are REVERSE and the right motors FORWARD. All motors have encoders.
- **Strafe sign:** in the autos, `FL=f+s-t, BL=f-s-t, FR=f-s+t, BR=f+s+t`, and s>0 strafes **LEFT**.
  `DriveMode` uses its own mix with `strafe = left_stick_x`; the teacher believes it's correct. Don't "fix"
  signs without a test on the robot.
- **Pinpoint:** with the encoder directions FORWARD, FORWARD, driving forward reads **negative x** and driving
  left reads **negative y**. The autos measure distance traveled with `Math.hypot`, so the signs don't matter there.
- **Shooter:** two goBILDA motors on one flywheel through miter gears. shooter1 FORWARD, shooter2 REVERSE.
  Top speed at full power is **1860 ticks/sec** (not the 2800 spec).
- **Bar servo** is an Axon (probably in continuous mode; see the README).

## Tools

- **FTC Dashboard works.** `@Config` values can be edited live at http://192.168.43.1:8080/dash. Changes are
  not saved, so good numbers have to be copied back into the code.
- **Build check:**
  - From a terminal: `./gradlew :TeamCode:compileDebugJavaWithJavac` in the repo root.
  - In Android Studio: Build > Make Project.
  - If you can't run commands (GUI agent): say so, keep edits small, and ask the teacher to build in Android
    Studio and paste any errors.
- **OpMode names** in `@TeleOp(name=...)` / `@Autonomous(name=...)` must be unique, or the Driver Station
  rejects the app.
- **Git:** the cleanup work is on the `deslop` branch. Students experiment on branches, and the teacher tags
  working versions (`comp-<event>`). Don't commit or push unless asked.

## Stale docs

`STUDENT_GUIDE.md`, `LIMELIGHT_GUIDE.md` and `TAG_SHOT_GUIDE.md` in the repo root describe deleted code
(Limelight, TagShot, TuningConfig). Don't trust them. Ask the teacher before deleting them.
