package org.firstinspires.ftc.teamcode.team;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/*
 * DRIVE MODE (the program the drivers run during teleop)
 *
 * CONTROLS
 *   Driver 1:  left stick = drive and strafe, right stick = turn
 *              left trigger / right trigger = turn the robot to a set angle
 *              B = emergency stop for the shooter
 *   Driver 2:  Y = shooter faster, X = shooter slower, B = emergency stop for the shooter
 *              A (hold) = intake, left bumper (hold) = windmill, dpad down (hold) = run both backward
 *              RIGHT BUMPER (hold) = AUTO-FEED: shoots one ball at a time, the same way AutoUp does
 *              dpad right / left / up = bar servo positions
 *
 * WANT TO CHANGE A NUMBER? It is in the CONFIG section right below.
 * You can also change them live in FTC Dashboard (http://192.168.43.1:8080/dash).
 * Dashboard changes are NOT saved, so copy good numbers back here.
 */
@Config
@TeleOp(name = "DriveMode", group = "Linear OpMode")
public class DriveMode extends LinearOpMode {

    // ======================= CONFIG =======================
    // ---- Shooter PIDF (our own, in the SHOOTER section of the loop) ----
    // Changes in Dashboard take effect right away, no re-INIT needed.
    // Tuning order: P = I = D = 0. Tune F until the speed settles just UNDER the target.
    //               Then raise P until it gets there fast without overshooting. Leave I and D at 0 unless needed.
    /** F: power needed per tick/sec of speed. Full power (1.0) gave 1860 ticks/sec (measured 2026-12-01), so F = 1 / 1860. */
    public static double SHOOTER_F = 0.00055;
    /** P: extra power per tick/sec we are too slow. 0.0005 means 100 ticks/sec slow adds 0.01 power. */
    public static double SHOOTER_P = 0.0016;
    public static double SHOOTER_I = 0;
    public static double SHOOTER_D = 0;
    /** I only adds up when we are this close (ticks/sec) to the target, so it can't build up during spin-up and overshoot. */
    public static double SHOOTER_I_ZONE = 100;
    /** Shooter speed (ticks/sec) for a setting of 1.0. Speed = setting x this. Top speed is 1860, so this
     *  is set a little under that: every setting from 0.2 to 1.0 is then reachable. */
    public static double SHOOTER_MAX_TPS = 1750;
    /** "READY" shows when the flywheel is within this many ticks/sec of the target. */
    public static double SHOOTER_READY_TPS = 50;

    // ---- Intake and windmill ----
    public static double INTAKE_POWER = 1.0;
    public static double WINDMILL_POWER = 1.0;

    // ---- AUTO-FEED (driver 2 holds RIGHT BUMPER). Copied from AutoUp, where these numbers were tuned. ----
    /** A pulse only starts when the flywheel is within this many ticks/sec of the target.
     *  Was 15, but the speed reading bounces more than that, so it never stayed in long enough to feed (12-12). */
    public static double FEED_START_TPS = 35;
    /** The flywheel must stay within FEED_START_TPS this long before each pulse, so the swing after a shot is over. */
    public static double SETTLE_SECONDS = 0.5;
    /** How long each pulse runs the intake and windmill: about ONE ball. */
    public static double FEED_PULSE_SECONDS = 0.25;
    /** *** FEED BOOST ***  Extra shooter power when a pulse starts, so the flywheel is ready for the ball hitting it. */
    public static double FEED_BOOST = 0.1;
    /** How long the boost lasts, counted from the start of each pulse. */
    public static double FEED_BOOST_SECONDS = 0.4;

    // ---- Snap turn (driver 1 triggers) ----
    public static double SNAP_LEFT_DEG = 45;       // left trigger turns to this heading
    public static double SNAP_RIGHT_DEG = -45;     // right trigger turns to this heading
    public static double SNAP_KP = 0.03;           // turn power per degree of error
    public static double SNAP_MAX_POWER = 0.6;
    public static double SNAP_DONE_DEG = 1.5;      // close enough, stop turning
    public static double SNAP_YAW_SIGN = 1;
    public static double BAR_TOP = 0.95;// flip to -1 if it turns away from the target
    public static double BAR_MIDDLE = 0.7;
    public static double BAR_BOTTOM = 0.6;

    // ---- Drive motors ----
    /** false = plain power (how it has always run). true = each wheel uses its encoder to hold its speed,
     *  which makes all four wheels match. Before turning this on, drive forward and check that all four
     *  "wheel speed" lines in telemetry read POSITIVE. A backward encoder makes that wheel run away.
     *  Applied at INIT. */
    public static boolean DRIVE_USE_ENCODERS = false;

    // ======================= ROBOT PARTS =======================
    // The names in quotes below must match the Robot Configuration.
    private DcMotorEx frontLeftDrive, backLeftDrive, frontRightDrive, backRightDrive;
    private DcMotorEx shooter1, shooter2;
    private DcMotor intake, windmill;
    private GoBildaPinpointDriver pinpoint;   // tells us which way the robot faces (for snap turn)
    private Servo barServo;

    @Override
    public void runOpMode() {

        // ================= STEP 1: connect to the robot's parts =================
        frontLeftDrive = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRightDrive = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeftDrive = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRightDrive = hardwareMap.get(DcMotorEx.class, "backRight");
        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        intake = hardwareMap.get(DcMotor.class, "intake");
        windmill = hardwareMap.get(DcMotor.class, "windmill");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        barServo = hardwareMap.get(Servo.class, "barServo");

        // ================= STEP 2: set up each motor =================
        // If the robot drives backward when you push the stick forward, flip FORWARD and REVERSE here.
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        // BRAKE = wheels hold still when the stick is let go, instead of coasting.
        // Run mode is set every time, so we never inherit whatever the last OpMode left behind.
        DcMotor.RunMode driveMode = DRIVE_USE_ENCODERS
                ? DcMotor.RunMode.RUN_USING_ENCODER
                : DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        for (DcMotorEx m : new DcMotorEx[]{frontLeftDrive, backLeftDrive, frontRightDrive, backRightDrive}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(driveMode);
        }

        // Shooter: two motors on one flywheel. shooter2 is REVERSE or the two motors fight.
        shooter1.setDirection(DcMotor.Direction.FORWARD);
        shooter2.setDirection(DcMotor.Direction.REVERSE);
        // RUN_WITHOUT_ENCODER = the motor just takes the power we give it. Our PIDF in the loop decides that power.
        // (The encoders still count, so we can still read the speed.)
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setDirection(DcMotor.Direction.FORWARD);
        //windmill.setDirection(DcMotor.Direction.FORWARD);
        // BRAKE = stop right away at power 0 instead of coasting, so a ball doesn't creep into the flywheel
        // after the button is let go or a feed pulse ends. (Same as AutoUp.)
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        windmill.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Pinpoint setup (same as AutoUp). We do NOT reset it, so the heading carries over from auto.
        pinpoint.setOffsets(-84.0, -168.0, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);

        barServo.setPosition(1.0);
        telemetry.addData("Status", "Initialized. Press START.");
        telemetry.update();
        waitForStart();

        // ================= STEP 3: things we remember between loops =================
        double shooterSetting = 0.2;        // 0.2 = 20% speed. Driver 2 raises or lowers it.
        boolean yWasPressed = false;        // lets us count one tap as one step, not a held button
        boolean xWasPressed = false;
        double shooterIntegral = 0;         // PIDF "I": error added up over time
        double shooterLastError = 0;        // PIDF "D": last loop's error, to see how fast it changes
        ElapsedTime shooterTimer = new ElapsedTime();   // time between loops, for I and D
        // AUTO-FEED (right bumper) remembers these between loops. Same as AutoUp.
        boolean feeding = false;                        // true while a feed pulse is running
        ElapsedTime feedTimer = new ElapsedTime();      // how long the current pulse has run
        ElapsedTime readyTimer = new ElapsedTime();     // how long the flywheel has stayed at speed without a break
        int pulses = 0;                                 // how many feed pulses since the bumper was pressed

        // ================= STEP 4: the loop. Everything below repeats until STOP. =================
        while (opModeIsActive()) {
            pinpoint.update();   // get a fresh angle
            double heading = pinpoint.getPosition().getHeading(AngleUnit.DEGREES);

            // ---------- DRIVING ----------
            double forward = -gamepad1.left_stick_y;   // stick forward is negative, so flip it
            double strafe = gamepad1.left_stick_x;     // sideways
            double turn = -gamepad1.right_stick_x;     // flipped because this robot turns the other way

            // ---------- SNAP TURN: hold a trigger and the robot turns to a set angle ----------
            boolean snapping = gamepad1.left_trigger > 0.5 || gamepad1.right_trigger > 0.5;
            double snapAngle = gamepad1.left_trigger > 0.5 ? SNAP_LEFT_DEG : SNAP_RIGHT_DEG;
            if (snapping) {
                // How far off are we? (angle we want) minus (angle we have), wrapped to -180..180.
                double angleError = AngleUnit.normalizeDegrees(snapAngle - heading);
                if (Math.abs(angleError) < SNAP_DONE_DEG) {
                    turn = 0;   // close enough, stop turning
                } else {
                    // Turn faster when far away, slower when close. Never faster than the max.
                    turn = SNAP_YAW_SIGN * SNAP_KP * angleError;
                    turn = Math.max(-SNAP_MAX_POWER, Math.min(SNAP_MAX_POWER, turn));
                }
            }

            // Mix the three movements into a power for each wheel.
            double frontLeftPower = forward + strafe + turn;
            double frontRightPower = forward - strafe - turn;
            double backLeftPower = forward - strafe + turn;
            double backRightPower = forward + strafe - turn;

            // Motors cannot go above 1.0. If any wheel is over, shrink all four by the same amount.
            double biggest = Math.max(Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                    Math.max(Math.abs(backLeftPower), Math.abs(backRightPower)));
            if (biggest > 1.0) {
                frontLeftPower /= biggest;
                frontRightPower /= biggest;
                backLeftPower /= biggest;
                backRightPower /= biggest;
            }

            frontLeftDrive.setPower(frontLeftPower);
            frontRightDrive.setPower(frontRightPower);
            backLeftDrive.setPower(backLeftPower);
            backRightDrive.setPower(backRightPower);

            // ---------- SHOOTER ----------
            // One tap of Y or X (driver 2) changes the setting by 0.01.
            if (gamepad2.y && !yWasPressed) {
                shooterSetting = Math.min(1.0, Math.round((shooterSetting + 0.01) * 100) / 100.0);
            }
            if (gamepad2.x && !xWasPressed) {
                shooterSetting = Math.max(0.2, Math.round((shooterSetting - 0.01) * 100) / 100.0);
            }
            yWasPressed = gamepad2.y;
            xWasPressed = gamepad2.x;

            boolean shooterStop = gamepad1.b || gamepad2.b;   // emergency stop
            double shooterTarget = shooterStop ? 0.0 : shooterSetting * SHOOTER_MAX_TPS;
            // *** SHOOTER PIDF ***
            // Both motors turn the SAME flywheel, so we measure its speed once and give BOTH motors the SAME power.
            // (The SDK's setVelocity runs a separate controller inside each motor, and the two fought each other.)
            double shooterSpeed = (shooter1.getVelocity() + shooter2.getVelocity()) / 2.0;   // average of both encoders
            double shooterError = shooterTarget - shooterSpeed;   // + means too slow, - means too fast
            double dt = shooterTimer.seconds();                   // seconds since last loop
            shooterTimer.reset();

            // I: add up the error over time, but only when close to the target (see SHOOTER_I_ZONE).
            if (Math.abs(shooterError) < SHOOTER_I_ZONE) {
                shooterIntegral += shooterError * dt;
            } else {
                shooterIntegral = 0;
            }
            // D: how fast the error is changing.
            double shooterDerivative = (dt > 0) ? (shooterError - shooterLastError) / dt : 0;
            shooterLastError = shooterError;

            double shooterPower = SHOOTER_F * shooterTarget          // F: the power we expect this speed needs
                                + SHOOTER_P * shooterError           // P: push harder the further off we are
                                + SHOOTER_I * shooterIntegral        // I: fix a small error that won't go away
                                + SHOOTER_D * shooterDerivative;     // D: resist fast changes
            if (shooterTarget == 0) {
                shooterPower = 0;        // stopped: no power, and forget the old I
                shooterIntegral = 0;
            }
            // *** FEED BOOST *** (NEW, copied from AutoUp) Only while auto-feeding (right bumper held):
            // for FEED_BOOST_SECONDS after a pulse starts, add FEED_BOOST power so the flywheel is ready for the ball.
            boolean autoFeed = gamepad2.right_bumper;
            boolean boosting = autoFeed && pulses > 0 && feedTimer.seconds() < FEED_BOOST_SECONDS;
            if (boosting) {
                shooterPower += FEED_BOOST;
            }
            shooterPower = Range.clip(shooterPower, 0, 1);   // motors only take 0 to 1 (we never drive it backward)
            shooter1.setPower(shooterPower);
            shooter2.setPower(shooterPower);

            boolean shooterReady = shooterTarget > 0 && Math.abs(shooterError) <= SHOOTER_READY_TPS;
            // "At speed" for auto-feed is tighter than READY: within FEED_START_TPS of the target.
            boolean atSpeed = shooterTarget > 0 && Math.abs(shooterError) <= FEED_START_TPS;

            // ---------- INTAKE and WINDMILL ----------
            if (gamepad2.dpad_down) {
                // Outtake: run both backward.
                intake.setPower(-INTAKE_POWER);
                windmill.setPower(-WINDMILL_POWER);
                feeding = false;
                readyTimer.reset();
            } else if (autoFeed) {
                // *** AUTO-FEED (NEW): same as AutoUp's "FEED ONE BALL AT A TIME" ***
                //   1. Wait until the flywheel has stayed AT SPEED (within FEED_START_TPS) for SETTLE_SECONDS.
                //   2. Run a short pulse (FEED_PULSE_SECONDS), about one ball. The FEED BOOST starts with it.
                //   3. Stop, and go back to step 1. Let go of the bumper to stop feeding.
                if (!atSpeed) {
                    readyTimer.reset();          // not at speed: the "stayed at speed" clock starts over
                }
                if (!feeding && readyTimer.seconds() >= SETTLE_SECONDS) {
                    feeding = true;              // settled: start a pulse
                    feedTimer.reset();
                    pulses++;
                }
                // End early only if the flywheel got too SLOW (the ball was shot). Too fast is just the boost.
                if (feeding && (feedTimer.seconds() >= FEED_PULSE_SECONDS || shooterError > SHOOTER_READY_TPS)) {
                    feeding = false;
                    readyTimer.reset();          // make the next ball wait the full settle time
                }
                intake.setPower(feeding ? INTAKE_POWER : 0.0);
                windmill.setPower(feeding ? WINDMILL_POWER : 0.0);
            } else {
                // Bumper let go: forget the auto-feed, so the next press starts with a full settle wait.
                feeding = false;
                pulses = 0;
                readyTimer.reset();
                intake.setPower(gamepad2.a ? INTAKE_POWER : 0.0);
                windmill.setPower(gamepad2.left_bumper ? WINDMILL_POWER : 0.0);
            }

            // ---------- BAR SERVO ----------
            if (gamepad2.dpad_left) {
                barServo.setPosition(BAR_MIDDLE);
            } else if (gamepad2.dpad_right) {
                barServo.setPosition(BAR_BOTTOM);
            } else if (gamepad2.dpad_up) {
                barServo.setPosition(BAR_TOP);
            }

            // ---------- WHAT THE DRIVERS SEE ----------
            telemetry.addData("Shooter", shooterStop ? "E-STOP" : (shooterReady ? "READY" : "spooling..."));
            telemetry.addData("Shooter setting", "%.2f", shooterSetting);
            telemetry.addData("Auto-feed (RB)", !autoFeed ? "off"
                    : (feeding ? "FEEDING" : (atSpeed ? "AT SPEED - settling" : "waiting for speed"))
                    + "  pulses " + pulses + (boosting ? "  BOOST" : ""));
            telemetry.addData("Shooter target / actual", "%.0f / %.0f", shooterTarget, shooterSpeed);
            telemetry.addData("Shooter1 / Shooter2 actual", "%.0f / %.0f",
                    shooter1.getVelocity(), shooter2.getVelocity());
            telemetry.addData("Shooter power", "%.3f", shooterPower);
            telemetry.addData("Angle (deg)", "%.1f", heading);
            telemetry.addData("Snap turn", snapping ? "going to " + snapAngle : "off");
            telemetry.addData("Bar servo position", "%.2f", barServo.getPosition());

            // ---------- DRIFT CHECK ----------
            // Sticks: with hands OFF the controller these should all read 0.00. If not, that stick drifts.
            telemetry.addData("Stick fwd / strafe / turn", "%.2f / %.2f / %.2f", forward, strafe, turn);
            // Powers we asked for, and how fast each wheel actually turns (ticks/sec).
            // Driving straight forward, all four speeds should be about the same. A slow one is the suspect.
            telemetry.addData("Power  FL / FR", "%.2f / %.2f", frontLeftPower, frontRightPower);
            telemetry.addData("Power  BL / BR", "%.2f / %.2f", backLeftPower, backRightPower);
            telemetry.addData("Wheel speed FL / FR", "%.0f / %.0f",
                    frontLeftDrive.getVelocity(), frontRightDrive.getVelocity());
            telemetry.addData("Wheel speed BL / BR", "%.0f / %.0f",
                    backLeftDrive.getVelocity(), backRightDrive.getVelocity());
            telemetry.update();
        }

        shooter1.setPower(0);
        shooter2.setPower(0);
    }
}
