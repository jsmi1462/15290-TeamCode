package org.firstinspires.ftc.teamcode.team;

import static org.firstinspires.ftc.teamcode.team.DriveMode.SHOOTER_I_ZONE;
import static org.firstinspires.ftc.teamcode.team.DriveMode.SHOOTER_MAX_TPS;
import static org.firstinspires.ftc.teamcode.team.DriveMode.SHOOTER_READY_TPS;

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
 * Spin up the shooter, drive to the shooting spot, shoot, then drive away.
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
    // ---- Shooter PIDF (the SDK's built-in velocity controller, see setVelocityPIDFCoefficients below) ----
    public static double SHOOTER_P = 0.0016;
    public static double SHOOTER_I = 0;
    public static double SHOOTER_D = 0;
    public static double SHOOTER_F = 0.00055;   // = 32767 / 1860, our measured top speed at full power (2026-12-01)
    /** Shooter speed in encoder ticks per second. (Was 0.31 x 2800.) */
    public static double SHOOTER_VELOCITY = 868;
    /** How long to let the shooter spin up before driving. */
    public static double SPIN_UP_SECONDS = 3;
    /** How long to run the intake and windmill to feed the balls. */
    public static double FEED_SECONDS = 3;

    // ---- Driving ----
    public static double DRIVE_POWER = 0.3;            // wheel power while moving (0 to 1)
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


    double shooterSetting = 0.38;        // 0.2 = 20% speed. Driver 2 raises or lowers it.
    double shooterIntegral = 0;         // PIDF "I": error added up over time
    double shooterLastError = 0;
    ElapsedTime shooterTimer = new ElapsedTime();

    ElapsedTime fullTimer = new ElapsedTime();

    // ======================= THE PATH =======================
    @Override
    public void runOpMode() {
        initRobot();
        waitForStart();
        rememberHeading();

        // Spin up the shooter. It keeps spinning until the end of the auto.
        shooter1.setVelocity(SHOOTER_VELOCITY);
        shooter2.setVelocity(SHOOTER_VELOCITY);
        waitAndShowShooter("Spinning up", SPIN_UP_SECONDS);

        // Shoot: feed the balls into the spinning shooter.

        // OLD SHOOTING:
        // windmill.setPower(1);
        // waitAndShowShooter("Feeding", FEED_SECONDS);
        // windmill.setPower(0);

        // NEW SHOOTING:
        double shooterTarget = shooterSetting * SHOOTER_MAX_TPS;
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
        shooterPower = Range.clip(shooterPower, 0, 1);   // motors only take 0 to 1 (we never drive it backward)

        boolean shooterReady = shooterTarget > 0 && Math.abs(shooterError) <= SHOOTER_READY_TPS;

        if (shooterReady) {
            shooter1.setPower(shooterPower);
            shooter2.setPower(shooterPower);
        }

        while (opModeIsActive()) {
            telemetry.addData("Seconds timer", fullTimer.seconds());
            telemetry.update();
            
            if (fullTimer.seconds() > 10) {
                forward(27);
                strafeLeft(42);
                forward(50);

                // Stop everything.
                stopDrive();
                shooter1.setVelocity(0);
                shooter2.setVelocity(0);
            }

        }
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
        // RUN_USING_ENCODER = the motor uses its encoder to hold the speed we ask for with setVelocity().
        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // *** SHOOTER PIDF: this is the ONLY place the PIDF numbers go to the motors. ***
        shooter1.setVelocityPIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);
        shooter2.setVelocityPIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);

        // ---- Intake and windmill ----
        intake = hardwareMap.get(DcMotor.class, "intake");
        windmill = hardwareMap.get(DcMotor.class, "windmill");
        intake.setDirection(DcMotor.Direction.FORWARD);
        windmill.setDirection(DcMotor.Direction.FORWARD);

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

    // ======================= SHOOTER =======================
    /** Wait `seconds` while showing the shooter's target and actual speeds. */
    private void waitAndShowShooter(String what, double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            telemetry.addData("Step", "%s  %.1f of %.1f s", what, timer.seconds(), seconds);
            telemetry.addData("Shooter target", "%.0f", SHOOTER_VELOCITY);
            telemetry.addData("Shooter1 / Shooter2 actual", "%.0f / %.0f",
                    shooter1.getVelocity(), shooter2.getVelocity());
            telemetry.update();
        }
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
