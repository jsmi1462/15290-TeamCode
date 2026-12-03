package org.firstinspires.ftc.teamcode.team;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "TestBar")
public class TestBar extends LinearOpMode {
    private Servo barServo;

    @Override
    public void runOpMode() {

        barServo = hardwareMap.get(Servo.class, "barServo");

        waitForStart();

        while (opModeIsActive()) {
            
            if (gamepad2.dpad_up) {
                barServo.setPosition(0.95);
            }

            else if (gamepad2.dpad_right) {
                barServo.setPosition(0.6);
            }

            else if (gamepad2.dpad_left) {
                barServo.setPosition(0.7);
            }
            telemetry.addData("Servo Position", "%.1f", barServo.getPosition());
            telemetry.update();
        }
    }
}
