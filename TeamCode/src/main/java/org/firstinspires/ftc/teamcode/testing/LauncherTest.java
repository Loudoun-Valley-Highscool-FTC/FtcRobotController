package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

@TeleOp(name = "Launcher Test", group = "Test")
public class LauncherTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotorEx launcher = hardwareMap.get(DcMotorEx.class, RobotHardware.LAUNCHER_NAME);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Live-adjustable target; starts at the configured default.
        double target = RobotHardware.LAUNCHER_VELOCITY;

        telemetry.addLine("Launcher found. Press PLAY to spin.");
        telemetry.addLine("A = spin at target, B = stop. Dpad up/down = adjust target.");
        telemetry.update();

        waitForStart();

        boolean spinning = false;
        boolean prevUp = false, prevDown = false;

        while (opModeIsActive()) {
            if (gamepad1.dpad_up && !prevUp) {
                target = Math.min(RobotHardware.LAUNCHER_VELOCITY_MAX,
                        target + RobotHardware.LAUNCHER_VELOCITY_STEP);
            } else if (gamepad1.dpad_down && !prevDown) {
                target = Math.max(RobotHardware.LAUNCHER_VELOCITY_MIN,
                        target - RobotHardware.LAUNCHER_VELOCITY_STEP);
            }
            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;

            if (gamepad1.a) spinning = true;
            if (gamepad1.b) spinning = false;

            launcher.setVelocity(spinning ? target : 0);

            double actual = launcher.getVelocity();
            telemetry.addData("Spinning", spinning ? "YES" : "no");
            telemetry.addData("Target", "%.0f t/s", target);
            telemetry.addData("Actual", "%.0f t/s", actual);
            telemetry.addData("At speed",
                    Math.abs(actual - target) < RobotHardware.LAUNCHER_AT_SPEED_TOL ? "YES" : "no");
            telemetry.update();
        }

        launcher.setVelocity(0);
    }
}
