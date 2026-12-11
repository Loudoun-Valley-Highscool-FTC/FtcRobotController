package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.path.Position2D;
import org.firstinspires.ftc.teamcode.path.RoMap;

import java.util.List;

/**
 * Interactive Test OpMode for sending custom heading, speed, and time commands,
 * or triggering Return To Home (RTH) directly on the robot or simulator.
 */
@TeleOp(name = "Simple OpMode Test Runner", group = "Test")
public class PathTrackerTestOpMode extends LinearOpMode {

    @Override
    public void runOpMode() {
        RobotHardware robot = new RobotHardware(this);
        robot.init();

        // 12x12 ft field with starting home position at (-6, -6)
        Position2D homePosition = new Position2D(-6.0, -6.0, 0.0);
        RoMap map = new RoMap(12.0, homePosition);

        waitForStart();

        double testSpeed = 0.5;
        double testAngle = 45.0;
        double testTimeSec = 2.0;

        boolean aPressedLast = false;
        boolean bPressedLast = false;
        boolean xPressedLast = false;
        boolean yPressedLast = false;
        boolean prevDpadUp = false;
        boolean prevDpadDown = false;
        boolean prevDpadLeft = false;
        boolean prevDpadRight = false;

        while (opModeIsActive()) {
            // Manual arcade drive override
            double drive = -gamepad1.left_stick_y * 0.5;
            double turn  = gamepad1.left_stick_x * 0.5;
            robot.arcadeDrive(drive, turn);

            // Adjust test speed via D-Pad Up / Down
            if (gamepad1.dpad_up && !prevDpadUp) {
                testSpeed = Math.min(1.0, testSpeed + 0.1);
            }
            prevDpadUp = gamepad1.dpad_up;

            if (gamepad1.dpad_down && !prevDpadDown) {
                testSpeed = Math.max(0.1, testSpeed - 0.1);
            }
            prevDpadDown = gamepad1.dpad_down;

            // Adjust test angle heading via D-Pad Left / Right
            if (gamepad1.dpad_right && !prevDpadRight) {
                testAngle = Position2D.fromDegrees(0, 0, testAngle + 15.0).getHeadingDegrees();
            }
            prevDpadRight = gamepad1.dpad_right;

            if (gamepad1.dpad_left && !prevDpadLeft) {
                testAngle = Position2D.fromDegrees(0, 0, testAngle - 15.0).getHeadingDegrees();
            }
            prevDpadLeft = gamepad1.dpad_left;

            // Button A: Execute custom command (heading, speed, time)
            if (gamepad1.a && !aPressedLast) {
                map.updatePosition(testAngle, testSpeed, testTimeSec, false);
                robot.arcadeDrive(testSpeed, 0.0);
                sleep((long) (testTimeSec * 1000));
                robot.stop();
            }
            aPressedLast = gamepad1.a;

            // Button B: Execute Direct Return To Home (RTH)
            if (gamepad1.b && !bPressedLast && !map.isOutOfBounds()) {
                List<RoMap.MovementStep> directRoute = map.calculateDirectRoute(testSpeed);
                for (RoMap.MovementStep step : directRoute) {
                    double startTime = getRuntime();
                    while (opModeIsActive() && (getRuntime() - startTime) < step.timeSeconds) {
                        robot.arcadeDrive(step.speed, 0.0);
                    }
                    robot.stop();
                }
                map.updatePosition(-6.0, -6.0, 0.0);
            }
            bPressedLast = gamepad1.b;

            // Button X: Execute Edge Return To Home
            if (gamepad1.x && !xPressedLast && !map.isOutOfBounds()) {
                List<RoMap.MovementStep> edgeRoute = map.calculateEdgeRoute(testSpeed);
                for (RoMap.MovementStep step : edgeRoute) {
                    double startTime = getRuntime();
                    while (opModeIsActive() && (getRuntime() - startTime) < step.timeSeconds) {
                        robot.arcadeDrive(step.speed, 0.0);
                    }
                    robot.stop();
                }
                map.updatePosition(-6.0, -6.0, 0.0);
            }
            xPressedLast = gamepad1.x;

            // Button Y: Run Self Tests
            if (gamepad1.y && !yPressedLast) {
                try {
                    FTCPathTrackerUnitTest.runTests();
                    telemetry.addData("Self Test", "ALL UNIT TESTS PASSED!");
                } catch (Exception e) {
                    telemetry.addData("Self Test FAILED", e.getMessage());
                }
            }
            yPressedLast = gamepad1.y;

            telemetry.addData("Command Settings", "Speed: %.1f | Angle: %.0f deg | Time: %.1fs",
                    testSpeed, testAngle, testTimeSec);
            telemetry.addData("Current Position", map.getCurrentPosition().toString());
            telemetry.addLine("\nControls:");
            telemetry.addLine(" [DPad Up/Down] Speed | [DPad Left/Right] Angle");
            telemetry.addLine(" [A] Run Command | [B] RTH Direct | [X] RTH Edge | [Y] Unit Tests");
            telemetry.update();

            sleep(20);
        }

        robot.stop();
    }
}
