package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

@TeleOp(name = "Basic TeleOp", group = "TeleOp")
public class BasicTeleOp extends LinearOpMode {

    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final double STICK_DEADBAND = 0.05;
    private static final double TURN_SCALE = 0.65;

    private final RobotHardware robot = new RobotHardware(this);

    // Toggle states
    private boolean intakeOn = false;
    private boolean launcherOn = false;
    private boolean wasReady = false;
    private boolean servosOpen = false;

    // Previous button states for rising-edge detection
    private boolean prevIntakeButton = false;
    private boolean prevLauncherButton = false;
    private boolean prevServoButton = false;
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;

    @Override
    public void runOpMode() {
        robot.init();
        robot.closeServos();

        telemetry.addLine("Initialized. Press Play to start.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double drive = shape(-gamepad1.left_stick_y);
            double turn  = shape(gamepad1.right_stick_x) * TURN_SCALE;
            robot.arcadeDrive(drive, turn);

            boolean intakeButton = gamepad1.left_trigger > TRIGGER_THRESHOLD;
            if (intakeButton && !prevIntakeButton) {
                intakeOn = !intakeOn;
            }
            prevIntakeButton = intakeButton;
            robot.setIntakePower(intakeOn ? RobotHardware.INTAKE_POWER : 0);

            boolean launcherButton = gamepad1.right_bumper;
            if (launcherButton && !prevLauncherButton) {
                launcherOn = !launcherOn;
            }
            prevLauncherButton = launcherButton;
            robot.Shoot(launcherOn);

            boolean ready = launcherOn && robot.launcherAtSpeed();
            if (ready && !wasReady) {
                gamepad1.rumbleBlips(2); // launcher is at speed
            }
            wasReady = ready;

            boolean servoButton = gamepad1.left_bumper;
            if (servoButton && !prevServoButton) {
                servosOpen = !servosOpen;
                if (servosOpen) {
                    robot.openServos();
                } else {
                    robot.closeServos();
                }
            }
            prevServoButton = servoButton;

            if (gamepad1.dpad_up && !prevDpadUp) {
                robot.changeLauncherVelocity(RobotHardware.LAUNCHER_VELOCITY_STEP);
            }
            prevDpadUp = gamepad1.dpad_up;
            if (gamepad1.dpad_down && !prevDpadDown) {
                robot.changeLauncherVelocity(-RobotHardware.LAUNCHER_VELOCITY_STEP);
            }
            prevDpadDown = gamepad1.dpad_down;

            boolean feeding = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            robot.feed(feeding);

            // Telemetry
            telemetry.addData("Drive", "%.2f", drive);
            telemetry.addData("Turn", "%.2f", turn);
            telemetry.addData("Intake", intakeOn ? "ON" : "off");
            telemetry.addData("Launcher", launcherOn ? "REVVING" : "off");
            telemetry.addData("Launcher Target", "%.0f t/s", robot.getLauncherSetVelocity());
            telemetry.addData("Launcher Actual", "%.0f t/s", robot.getLauncherVelocity());
            telemetry.addData("At Speed", robot.launcherAtSpeed() ? "YES" : "no");
            telemetry.addData("Servos", servosOpen ? "OPEN" : "closed");
            telemetry.addData("Guider", feeding ? "FEED" : "rest");
            telemetry.update();
        }

        robot.stop();
    }

    private static double shape(double   value) {
        if (Math.abs(value) < STICK_DEADBAND) {
            return 0.0;
        }
        return Math.copySign(value * value, value);
    }
}
