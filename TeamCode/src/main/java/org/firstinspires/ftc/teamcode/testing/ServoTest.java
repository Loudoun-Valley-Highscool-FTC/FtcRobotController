package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

@TeleOp(name = "Continuous Servo Test", group = "Test")
public class ServoTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        CRServo crServo = null;
        try {
            crServo = hardwareMap.get(CRServo.class, "guider");
        } catch (Exception e1) {
            try {
                crServo = hardwareMap.get(CRServo.class, "servo");
            } catch (Exception e2) {
                try {
                    crServo = hardwareMap.get(CRServo.class, "frontLeft");
                } catch (Exception ignored) {}
            }
        }

        if (crServo == null) {
            telemetry.addLine("[ERROR] No CRServo found on Port 1 ('guider', 'servo', 'frontLeft')!");
            telemetry.update();
        } else {
            telemetry.addLine("Continuous Rotation Servo on Port 1 initialized. Press PLAY to test.");
            telemetry.update();
        }

        waitForStart();

        double targetPower = 0.0;
        boolean prevDpadUp = false;
        boolean prevDpadDown = false;

        while (opModeIsActive()) {
            if (crServo != null) {
                // Safety Stop Button (START or BACK button)
                if (gamepad1.start || gamepad1.back) {
                    targetPower = 0.0;
                    crServo.setPower(0.0);
                    telemetry.addLine("[SAFETY STOP ACTIVATED]");
                } else {
                    // Gamepad controls: A = Stop (0.0), X = Full Forward (1.0), Y = Full Reverse (-1.0)
                    if (gamepad1.a) targetPower = 0.0;
                    if (gamepad1.x) targetPower = 1.0;
                    if (gamepad1.y) targetPower = -1.0;

                    // Step controls via D-Pad
                    if (gamepad1.dpad_up && !prevDpadUp) {
                        targetPower = Math.min(1.0, targetPower + 0.1);
                    }
                    prevDpadUp = gamepad1.dpad_up;

                    if (gamepad1.dpad_down && !prevDpadDown) {
                        targetPower = Math.max(-1.0, targetPower - 0.1);
                    }
                    prevDpadDown = gamepad1.dpad_down;

                    // Triggers override for analog variable speed control
                    if (gamepad1.right_trigger > 0.05) {
                        targetPower = gamepad1.right_trigger;
                    } else if (gamepad1.left_trigger > 0.05) {
                        targetPower = -gamepad1.left_trigger;
                    }

                    crServo.setPower(targetPower);
                }

                telemetry.addData("Commanded Power", "%.2f", targetPower);
                telemetry.addData("Direction", targetPower > 0 ? "FORWARD" : (targetPower < 0 ? "REVERSE" : "STOPPED"));
                telemetry.addLine("Controls: [START/BACK] SAFETY STOP | [A] Stop | [X] 1.0 | [Y] -1.0");
            } else {
                telemetry.addLine("[ERROR] CRServo Hardware Missing on Port 1!");
            }
            telemetry.update();
            sleep(20);
        }

        if (crServo != null) crServo.setPower(0.0);
    }
}
