package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/**
 * Tunes the launcher so its speed recovers quickly between shots.
 *
 *   A spin, B stop. X picks P, I, D or F. D-pad up/down changes it by 10%,
 *   D-pad left/right by 1%.
 *
 * Start with F (holds the speed), then P (recovers faster; lower it if the speed shakes).
 * Copy the final numbers into RobotHardware and set USE_CUSTOM_PIDF to true.
 */
@TeleOp(name = "Launcher PIDF Tuner", group = "Test")
public class LauncherPidfTuner extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotorEx launcher = hardwareMap.get(DcMotorEx.class, RobotHardware.LAUNCHER_NAME);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients start = launcher.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        double[] values = {start.p, start.i, start.d, start.f};
        String[] names = {"P", "I", "D", "F"};
        int selected = 3;
        boolean spinning = false;

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) spinning = true;
            if (gamepad1.bWasPressed()) spinning = false;
            if (gamepad1.xWasPressed()) selected = (selected + 1) % values.length;

            double change = 0;
            if (gamepad1.dpadUpWasPressed()) change = 0.1;
            if (gamepad1.dpadDownWasPressed()) change = -0.1;
            if (gamepad1.dpadRightWasPressed()) change = 0.01;
            if (gamepad1.dpadLeftWasPressed()) change = -0.01;
            if (change != 0) {
                // A value of 0 cannot grow by a percentage, so step it from 1.
                double base = values[selected] == 0 ? 1 : values[selected];
                values[selected] = Math.max(0, values[selected] + base * change);
                launcher.setVelocityPIDFCoefficients(values[0], values[1], values[2], values[3]);
            }

            launcher.setVelocity(spinning ? RobotHardware.LAUNCHER_VELOCITY : 0);

            for (int i = 0; i < values.length; i++) {
                telemetry.addData((i == selected ? "> " : "  ") + names[i], "%.3f", values[i]);
            }
            telemetry.addData("Target", "%.0f", RobotHardware.LAUNCHER_VELOCITY);
            telemetry.addData("Actual", "%.0f", launcher.getVelocity());
            telemetry.update();
        }

        launcher.setVelocity(0);
    }
}
