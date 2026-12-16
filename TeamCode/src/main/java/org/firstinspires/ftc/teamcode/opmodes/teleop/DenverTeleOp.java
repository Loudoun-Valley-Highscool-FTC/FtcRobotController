package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/**
 * Denver / claw control scheme.
 *
 * Left stick Y : drive forward / back (straight)
 * R1 (RB)      : turn right   (hold)
 * L1 (LB)      : turn left    (hold)
 * R2 (RT)      : Fire   - toggles launcher flywheel on/off
 * L2 (LT)      : Intake - toggles intake on/off
 * Square (X)   : Feeder - run guider while held
 * Triangle (Y) : EMPTY
 * Cross (A)    : Invert drive - toggles forward/back direction
 * Circle (B)   : EMPTY
 *
 * PlayStation button names map to the FTC SDK's Xbox-style fields as:
 *   Square = x, Triangle = y, Cross = a, Circle = b.
 */
@TeleOp(name = "Denver TeleOp", group = "TeleOp")
public class DenverTeleOp extends LinearOpMode {

    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final double STICK_DEADBAND = 0.05;
    private static final double TURN_POWER = 1.0;

    private final RobotHardware robot = new RobotHardware(this);

    // Toggle states
    private boolean intakeOn = false;
    private boolean launcherOn = false;
    private boolean inverted = false;

    // Previous button states for rising-edge detection
    private boolean prevFireButton = false;
    private boolean prevIntakeButton = false;
    private boolean prevInvertButton = false;
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;

    @Override
    public void runOpMode() {
        robot.init();
        robot.closeServos();

        telemetry.addLine("Denver TeleOp initialized. Press PLAY to start.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Cross (X): toggle inverted forward/back
            boolean invertButton = gamepad1.a;
            if (invertButton && !prevInvertButton) {
                inverted = !inverted;
            }
            prevInvertButton = invertButton;

            // Drive straight from left stick; turn from the bumpers (R1/L1).
            double drive = shape(-gamepad1.left_stick_y);
            if (inverted) {
                drive = -drive;
            }
            double turn = 0.0;
            if (gamepad1.right_bumper) {
                turn += TURN_POWER;   // R1: turn right
            }
            if (gamepad1.left_bumper) {
                turn -= TURN_POWER;   // L1: turn left
            }

            if (drive == 0.0 && turn != 0.0) {
                // Pure pivot: snappy, no cooldown when switching R1/L1.
                robot.pointTurn(turn);
            } else {
                robot.arcadeDrive(drive, turn);
            }

            // L2: toggle intake
            boolean intakeButton = gamepad1.left_trigger > TRIGGER_THRESHOLD;
            if (intakeButton && !prevIntakeButton) {
                intakeOn = !intakeOn;
            }
            prevIntakeButton = intakeButton;
            robot.setIntakePower(intakeOn ? RobotHardware.INTAKE_POWER : 0);

            // R2: Fire - toggle launcher flywheel
            boolean fireButton = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            if (fireButton && !prevFireButton) {
                launcherOn = !launcherOn;
            }
            prevFireButton = fireButton;
            robot.Shoot(launcherOn);

            // Square: Feeder - run the guider while held
            boolean feeding = gamepad1.x;
            robot.feed(feeding);

            // Dpad: trim launcher target velocity
            if (gamepad1.dpad_up && !prevDpadUp) {
                robot.changeLauncherVelocity(RobotHardware.LAUNCHER_VELOCITY_STEP);
            }
            prevDpadUp = gamepad1.dpad_up;
            if (gamepad1.dpad_down && !prevDpadDown) {
                robot.changeLauncherVelocity(-RobotHardware.LAUNCHER_VELOCITY_STEP);
            }
            prevDpadDown = gamepad1.dpad_down;

            // Telemetry
            telemetry.addData("Drive", "%.2f", drive);
            telemetry.addData("Turn", "%.2f", turn);
            telemetry.addData("Inverted (X)", inverted ? "YES" : "no");
            telemetry.addData("Intake (L2)", intakeOn ? "ON" : "off");
            telemetry.addData("Launcher (R2)", launcherOn ? "REVVING" : "off");
            telemetry.addData("Launcher Target", "%.0f t/s", robot.getLauncherSetVelocity());
            telemetry.addData("Launcher Actual", "%.0f t/s", robot.getLauncherVelocity());
            telemetry.addData("At Speed", robot.launcherAtSpeed() ? "YES" : "no");
            telemetry.addData("Feeder (Square)", feeding ? "FEED" : "rest");
            telemetry.update();
        }

        robot.stop();
    }

    private static double shape(double value) {
        if (Math.abs(value) < STICK_DEADBAND) {
            return 0.0;
        }
        return Math.copySign(value * value, value);
    }
}
