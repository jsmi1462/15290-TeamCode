package org.firstinspires.ftc.teamcode.team;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/*
 * AUTONOMOUS UP
 *
 * Run the shooter for SHOOT_SECONDS, then drive away.
 * While shooting, the intake and transfer feed the balls up ONLY when the flywheel is up to speed (READY).
 * Everything runs by itself: no buttons.
 * The whole path is in runOpMode() at the bottom. Each line finishes before the next one starts.
 * Distances are inches measured from where that move begins.
 *
 * Every number in the CONFIG section can be changed live in FTC Dashboard
 * (http://192.168.43.1:8080/dash). Dashboard changes are NOT saved, so copy good numbers back here.
 */
@Config
@Autonomous(name = "Autonomous Up", group = "Sensor")
public class AutoUp extends LinearOpMode {

    // ======================= CONFIG =======================
    // ---- Shooter PIDF (our own, in the shooting loop in runOpMode). Same numbers as DriveMode. ----
    /** F: power needed per tick/sec of speed. Full power (1.0) gave 1860 ticks/sec (measured 2026-12-01), so F = 1 / 1860. */
    public static double SHOOTER_F = 0.00055;
    /** P: extra power per tick/sec we are too slow. */
    public static double SHOOTER_P = 0.0016;
    public static double SHOOTER_I = 0;
    public static double SHOOTER_D = 0;
    /** I only adds up when we are this close (ticks/sec) to the target, so it can't build up during spin-up and overshoot. */
    public static double SHOOTER_I_ZONE = 100;
    /** Shooter speed (ticks/sec) for a setting of 1.0. Speed = setting x this. Same as DriveMode. */
    public static double SHOOTER_MAX_TPS = 1750;
    /** Shooter setting for this auto, like the driver's setting in DriveMode. 0.38 x 1750 = 665 ticks/sec. */
    public static double SHOOTER_SETTING = 0.36;
    /** "READY" shows when the flywheel is within this many ticks/sec of the target. */
    public static double SHOOTER_READY_TPS = 25;
    /** How long (seconds after PLAY) to run the shooter before driving away. */
    public static double SHOOT_SECONDS = 10;
    /** Transfer power while feeding balls up into the flywheel (same as DriveMode's WINDMILL_POWER). */
    public static double TRANSFER_POWER = 1.0;
    /** Intake power while feeding. The intake has to run WITH the transfer to push balls up the ramp. (Same as DriveMode.) */
    public static double INTAKE_POWER = 1.0;
    /** How long each feed pulse runs the intake and transfer: about long enough to send ONE ball. */
    public static double FEED_PULSE_SECONDS = 0.08;
    /** The flywheel must stay READY this long before the next pulse, so the PID's swing after a shot has settled. */
    public static double SETTLE_SECONDS = 0.6;
    /** A pulse only starts when the flywheel is within this many ticks/sec of the target.
     *  Was 15, but the speed reading bounces more than that, so it never stayed in long enough to feed (12-12). */
    public static double FEED_START_TPS = 35;
    /** *** FEED BOOST ***  Extra shooter power added when a pulse starts, so the flywheel is ready for the ball hitting it. */
    public static double FEED_BOOST = 0.1;
    /** How long the boost lasts, counted from the start of each pulse. */
    public static double FEED_BOOST_SECONDS = 0.05;

    // ---- Driving ----
    public static double DRIVE_POWER = 0.5;            // wheel power while moving (0 to 1)
    public static double TOLERANCE_IN = 0.5;           // stop this many inches early (the robot coasts a little)
    public static double HEADING_GAIN = 0.5;           // how hard to correct back to straight (verified sign)
    public static double MAX_HEADING_ERROR_RAD = 0.8;  // ~45 deg: something is wrong, stop instead of spinning
    public static double MOVE_TIMEOUT_S = 10.0;        // give up on a move that takes longer (stuck on a wall)

    // ---- Turning ----
    public static double TURN_KP = 0.025;              // turn power per degree of error
    public static double TURN_TOLERANCE_DEG = 1.0;     // stop within this many degrees
    public static double TURN_MAX_POWER = 0.6;
    public static double TURN_MIN_POWER = 0.12;        // enough power to actually move near the target

    // ======================= ROBOT PARTS =======================
    private DcMotor frontLeftDrive, backLeftDrive, frontRightDrive, backRightDrive;
    private DcMotorEx shooter1, shooter2;
    private DcMotor intake, windmill;
    private GoBildaPinpointDriver pinpoint;

    private double startHeadingRad;   // the heading forward()/strafeLeft() try to keep
    private boolean aborted = false;  // once true, every later move is skipped

    // ======================= THE PATH =======================
    @Override
    public void runOpMode() {
        initRobot();
        waitForStart();
        ElapsedTime fullTimer = new ElapsedTime();   // starts counting at PLAY
        rememberHeading();

        // ---------- SHOOT ----------
        // Things the shooter PIDF remembers between loops.
        double shooterIntegral = 0;         // PIDF "I": error added up over time
        double shooterLastError = 0;        // PIDF "D": last loop's error, to see how fast it changes
        ElapsedTime shooterTimer = new ElapsedTime();   // time between loops, for I and D

        // Things the feeder remembers between loops.
        boolean feeding = false;                       // true while a feed pulse is running
        ElapsedTime feedTimer = new ElapsedTime();     // how long the current pulse has run
        ElapsedTime readyTimer = new ElapsedTime();    // how long the flywheel has stayed READY without a break
        int pulses = 0;                                // how many feed pulses so far (for telemetry)

        while (opModeIsActive()) {
            double shooterTarget = SHOOTER_SETTING * SHOOTER_MAX_TPS;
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
            // *** FEED BOOST ***  The shooter knows a ball is coming: for FEED_BOOST_SECONDS after a pulse starts,
            // add FEED_BOOST power. The PID alone only reacts AFTER the ball has slowed the flywheel down.
            boolean boosting = pulses > 0 && feedTimer.seconds() < FEED_BOOST_SECONDS;
            if (boosting) {
                shooterPower += FEED_BOOST;
            }
            shooterPower = Range.clip(shooterPower, 0, 1);   // motors only take 0 to 1 (we never drive it backward)

            // Send the power EVERY loop (same as DriveMode). "Ready" is only for telemetry.
            shooter1.setPower(shooterPower);
            shooter2.setPower(shooterPower);

            boolean shooterReady = shooterTarget > 0 && Math.abs(shooterError) <= SHOOTER_READY_TPS;
            // "At speed" for feeding is tighter than READY: within FEED_START_TPS of the target.
            boolean atSpeed = shooterTarget > 0 && Math.abs(shooterError) <= FEED_START_TPS;

            // *** FEED ONE BALL AT A TIME ***
            // The intake pushes balls up the ramp and the transfer (roller column) lifts them into the flywheel.
            // (The transfer motor is still named "windmill" in the Robot Configuration, from an old design.)
            //
            // Each shot slows the flywheel. The PID then pushes hard, and the speed swings UP past the target.
            // If we fed while it was swinging, the next ball got shot too hard. So:
            //   1. Wait until the flywheel has stayed AT SPEED (within FEED_START_TPS) for SETTLE_SECONDS.
            //   2. Run a short pulse (FEED_PULSE_SECONDS), about one ball. The FEED BOOST starts with it.
            //   3. Stop, and go back to step 1.
            if (!atSpeed) {
                readyTimer.reset();          // not at speed: the "stayed at speed" clock starts over
            }
            if (!feeding && readyTimer.seconds() >= SETTLE_SECONDS) {
                feeding = true;              // settled: start a pulse
                feedTimer.reset();
                pulses++;
            }
            // End early only if the flywheel got too SLOW (the ball was shot). Too fast is just the boost, so keep feeding.
            if (feeding && (feedTimer.seconds() >= FEED_PULSE_SECONDS || shooterError > SHOOTER_READY_TPS)) {
                feeding = false;             // pulse is over, or the ball was shot (the flywheel slowed down)
                readyTimer.reset();          // make the next ball wait the full settle time
            }
            windmill.setPower(feeding ? TRANSFER_POWER : 0.0);
            intake.setPower(feeding ? INTAKE_POWER : 0.0);

            telemetry.addData("Step", "Shooting  %.1f of %.1f s", fullTimer.seconds(), SHOOT_SECONDS);
            telemetry.addData("Shooter", feeding ? "FEEDING" : (atSpeed ? "AT SPEED - settling" : (shooterReady ? "READY" : "spooling...")));
            telemetry.addData("Feed boost", boosting ? "ON" : "off");
            telemetry.addData("Feed pulses", pulses);
            telemetry.addData("Shooter target / actual", "%.0f / %.0f", shooterTarget, shooterSpeed);
            telemetry.addData("Shooter power", "%.3f", shooterPower);
            telemetry.update();

            // When time is up, leave the shooting loop and drive (below).
            if (fullTimer.seconds() > SHOOT_SECONDS) {
                break;
            }
        }

        windmill.setPower(0);   // done shooting: stop the transfer and intake before driving
        intake.setPower(0);

        // ---------- DRIVE AWAY ----------
        // The shooter keeps its last power while driving (the PIDF only runs in the loop above).
        forward(27);
        strafeLeft(42);
        forward(50);

        // Stop everything.
        stopDrive();
        shooter1.setPower(0);
        shooter2.setPower(0);
    }

    // ======================= SETUP =======================
    private void initRobot() {
        // ---- Drive motors ----
        frontLeftDrive = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontRight");
        backLeftDrive = hardwareMap.get(DcMotor.class, "backLeft");
        backRightDrive = hardwareMap.get(DcMotor.class, "backRight");
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // ---- Shooter: two motors on one flywheel. Directions must match DriveMode or they fight. ----
        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        shooter1.setDirection(DcMotor.Direction.FORWARD);
        shooter2.setDirection(DcMotor.Direction.REVERSE);
        // RUN_WITHOUT_ENCODER = the motor just takes the power we give it. Our PIDF in the shooting loop
        // decides that power. (The encoders still count, so we can still read the speed.)
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // ---- Intake and transfer ----
        // intake = picks balls up off the floor, and pushes them up the ramp into the transfer when shooting.
        // windmill = the TRANSFER (roller column that lifts balls to the flywheel). The name is left over
        //            from an old design; it must match the Robot Configuration, so don't rename it here.
        intake = hardwareMap.get(DcMotor.class, "intake");
        windmill = hardwareMap.get(DcMotor.class, "windmill");
        intake.setDirection(DcMotor.Direction.FORWARD);
        windmill.setDirection(DcMotor.Direction.FORWARD);
        // BRAKE = stop right away at power 0 instead of coasting, so a feed pulse doesn't push an extra ball.
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        windmill.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // ---- Pinpoint (tells us where we are and which way we face) ----
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(-84.0, -168.0, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();
        sleep(300); // let the IMU finish calibrating before reading

        telemetry.addData(">", "Robot Ready.  Press Play.");
        telemetry.update();
    }

    // ======================= DRIVING =======================
    // HOW EVERY MOVE WORKS:
    //   1. START: remember where the robot is right now.
    //   2. DRIVE: set the wheel powers.
    //   3. CHECK: every loop, measure how far we have gone from the start spot.
    //   4. STOP:  when distance traveled >= the distance we asked for, stop the wheels.
    // Distance traveled is always positive, so direction comes ONLY from the power sign below.
    private void forward(double inches)     { driveInches("Forward",      DRIVE_POWER,  0,            inches); }
    private void back(double inches)        { driveInches("Back",         -DRIVE_POWER, 0,            inches); }
    private void strafeLeft(double inches)  { driveInches("Strafe left",  0,            DRIVE_POWER,  inches); }
    private void strafeRight(double inches) { driveInches("Strafe right", 0,            -DRIVE_POWER, inches); }

    private void driveInches(String name, double forwardPower, double strafePower, double inches) {
        if (aborted) return;

        // 1. START: remember where we are.
        pinpoint.update();
        double startX = pinpoint.getPosition().getX(DistanceUnit.INCH);
        double startY = pinpoint.getPosition().getY(DistanceUnit.INCH);
        ElapsedTime moveTimer = new ElapsedTime();
        double traveled = 0;

        while (opModeIsActive()) {
            pinpoint.update(); // required every loop or the position never changes
            Pose2D pose = pinpoint.getPosition();
            double headingError = pose.getHeading(AngleUnit.RADIANS) - startHeadingRad;

            // 3. CHECK: how far have we gone? (Pythagorean theorem, always positive)
            double dx = pose.getX(DistanceUnit.INCH) - startX;
            double dy = pose.getY(DistanceUnit.INCH) - startY;
            traveled = Math.hypot(dx, dy);

            // 4. STOP: are we there yet?
            if (traveled >= inches - TOLERANCE_IN) break;

            // Safety stops. If either fires, the rest of the auto is skipped.
            if (Math.abs(headingError) > MAX_HEADING_ERROR_RAD || moveTimer.seconds() > MOVE_TIMEOUT_S) {
                aborted = true;
                break;
            }

            // 2. DRIVE (with a small turn to stay pointed straight).
            setWheels(forwardPower, strafePower, headingError * HEADING_GAIN);

            telemetry.addData("Move", name);
            telemetry.addData("Traveled", "%.1f of %.1f in", traveled, inches);
            telemetry.addData("Heading error (deg)", "%.1f", Math.toDegrees(headingError));
            telemetry.addData("Shooter1 / Shooter2 actual", "%.0f / %.0f",
                    shooter1.getVelocity(), shooter2.getVelocity());
            telemetry.update();
        }
        stopDrive();
        telemetry.addData("Finished", "%s: %.1f of %.1f in%s", name, traveled, inches, aborted ? "  (ABORTED)" : "");
        telemetry.update();
    }

    /** Turn left `degrees` from where we face now. */
    private void leftTurn(double degrees) {
        if (aborted) return;
        pinpoint.update();
        double targetHeading = pinpoint.getHeading(AngleUnit.DEGREES) + degrees;

        while (opModeIsActive()) {
            pinpoint.update();
            // Shortest angle from where we face to where we want to face (-180 to 180).
            double error = AngleUnit.normalizeDegrees(targetHeading - pinpoint.getHeading(AngleUnit.DEGREES));
            if (Math.abs(error) <= TURN_TOLERANCE_DEG) break;

            // Positive error = turn left (counterclockwise).
            double turnPower = Range.clip(error * TURN_KP, -TURN_MAX_POWER, TURN_MAX_POWER);
            if (Math.abs(turnPower) < TURN_MIN_POWER) {
                turnPower = Math.signum(error) * TURN_MIN_POWER;
            }
            frontLeftDrive.setPower(turnPower);
            backLeftDrive.setPower(turnPower);
            frontRightDrive.setPower(-turnPower);
            backRightDrive.setPower(-turnPower);
        }
        stopDrive();
        rememberHeading();   // the next forward()/strafeLeft() keeps this new direction
    }

    /** forward > 0 drives forward, strafe > 0 strafes LEFT on this robot, turn holds our heading. */
    private void setWheels(double forward, double strafe, double turn) {
        frontLeftDrive.setPower(forward + strafe - turn);
        backLeftDrive.setPower(forward - strafe - turn);
        frontRightDrive.setPower(forward - strafe + turn);
        backRightDrive.setPower(forward + strafe + turn);
    }

    private void stopDrive() {
        setWheels(0, 0, 0);
    }

    /** Save the heading we face now, so the next move drives straight along it. */
    private void rememberHeading() {
        pinpoint.update();
        startHeadingRad = pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
    }
}
