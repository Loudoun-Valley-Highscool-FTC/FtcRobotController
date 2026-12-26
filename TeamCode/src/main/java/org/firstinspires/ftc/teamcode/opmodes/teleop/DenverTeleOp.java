package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.ShotTable;
import org.firstinspires.ftc.teamcode.opmodes.auto.BiobuzzAuto;
import org.firstinspires.ftc.teamcode.vision.RobotVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

/**
 * Denver / claw control scheme.
 *
 * Left stick Y : drive forward / back (straight)
 * R1 (RB)      : turn right   (hold)
 * L1 (LB)      : turn left    (hold)
 * R2 (RT)      : Fire   - toggles launcher flywheel on/off
 * L2 (LT)      : Intake - toggles intake on/off
 * Square (X)   : Feeder - run guider while held
 * Triangle (Y) : Slow mode on/off, for lining up
 * D-pad right  : hold to feed even if the launcher is not at speed
 * Cross (A)    : Invert drive - toggles forward/back direction
 * Circle (B)   : Auto-aim - while held, pivot to center on the goal AprilTag
 *
 * PlayStation button names map to the FTC SDK's Xbox-style fields as:
 *   Square = x, Triangle = y, Cross = a, Circle = b.
 */
@TeleOp(name = "Denver TeleOp", group = "TeleOp")
public class DenverTeleOp extends LinearOpMode {

    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final double STICK_DEADBAND = 0.05;
    private static final double TURN_POWER = 0.6;
    private static final double SLOW_SCALE = 0.5;

    // --- Auto-aim (Circle / B) ---
    // Aims at our alliance's HIVE CELL that is up. D-pad left/right before START picks
    // blue/red; the default is the alliance last used in autonomous.
    private boolean redAlliance = BiobuzzAuto.lastAllianceRed;
    // Proportional gain: turn power per degree of bearing error.
    private static final double AIM_KP         = 0.025;
    // Minimum power to actually move the robot (overcomes static friction).
    private static final double AIM_MIN_POWER  = 0.12;
    // Cap on auto-aim turn power.
    private static final double AIM_MAX_POWER  = 0.5;
    // Stop turning once within this many degrees of centered.
    private static final double AIM_TOLERANCE  = 1.5;

    private final RobotHardware robot = new RobotHardware(this);
    private final TeleOpAssist assist = new TeleOpAssist(this, robot);
    private final RobotVision vision = new RobotVision(this);
    private boolean visionReady = false;

    // Toggle states
    private boolean intakeOn = false;
    private boolean launcherOn = false;
    private boolean inverted = false;
    private boolean slowMode = false;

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

        // Camera is optional: if it isn't configured/plugged in, teleop still runs
        // and auto-aim simply does nothing.
        try {
            vision.init();
            visionReady = true;
        } catch (Exception e) {
            visionReady = false;
        }

        telemetry.addLine("Denver TeleOp initialized. Press PLAY to start.");
        telemetry.addData("Camera", visionReady ? "ready" : "NOT found (auto-aim off)");
        telemetry.update();

        while (opModeInInit()) {
            if (gamepad1.dpad_left) redAlliance = false;
            if (gamepad1.dpad_right) redAlliance = true;
            telemetry.addData("Alliance (dpad left blue, right red)", redAlliance ? "RED" : "BLUE");
            telemetry.addData("Camera", visionReady ? "ready" : "NOT found (auto-aim off)");
            telemetry.update();
            sleep(20);
        }
        waitForStart();
        assist.start();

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

            // Triangle: slow mode
            if (gamepad1.yWasPressed()) {
                slowMode = !slowMode;
            }
            if (slowMode) {
                drive *= SLOW_SCALE;
                turn *= SLOW_SCALE;
            }

            // Circle (B): auto-aim at the goal tag. Takes priority over manual
            // driving while held.
            boolean aiming = gamepad1.b && visionReady;
            AprilTagClusterDetection goal = null;
            double aimBearing = 0.0;
            boolean aimLocked = false;

            if (aiming) {
                goal = upwardCell();
                if (goal != null) {
                    aimBearing = goal.ftcPose.bearing;
                    if (ShotTable.ENABLED) {
                        robot.setLauncherTargetVelocity(
                                ShotTable.velocityFor(goal.ftcPose.range));
                    }
                    if (Math.abs(aimBearing) <= AIM_TOLERANCE) {
                        // Centered: hold still.
                        aimLocked = true;
                        robot.pointTurn(0.0);
                    } else {
                        // Positive bearing means the tag is to the LEFT, so turn
                        // left (negative pointTurn). Scale by error, clamp, and
                        // enforce a minimum so the robot actually moves.
                        double power = AIM_KP * aimBearing;
                        power = Math.max(-AIM_MAX_POWER, Math.min(AIM_MAX_POWER, power));
                        if (Math.abs(power) < AIM_MIN_POWER) {
                            power = Math.copySign(AIM_MIN_POWER, power);
                        }
                        robot.pointTurn(-power);
                    }
                } else {
                    // Aiming requested but tag not visible: don't move.
                    robot.pointTurn(0.0);
                }
            } else if (turn != 0.0) {
                // A bumper is held: pivot in place, ignoring any forward stick
                // input so turning never moves the robot forward/back.
                robot.pointTurn(turn);
            } else {
                robot.arcadeDrive(drive, 0.0);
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
            boolean feeding = assist.update(launcherOn, gamepad1.x);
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
            telemetry.addData("Slow mode (Triangle)", slowMode ? "ON" : "off");
            telemetry.addData("Inverted (X)", inverted ? "YES" : "no");
            telemetry.addData("Intake (L2)", intakeOn ? "ON" : "off");
            telemetry.addData("Launcher (R2)", launcherOn ? "REVVING" : "off");
            telemetry.addData("Launcher Target", "%.0f t/s", robot.getLauncherSetVelocity());
            telemetry.addData("Launcher Actual", "%.0f t/s", robot.getLauncherVelocity());
            telemetry.addData("At Speed", robot.launcherAtSpeed() ? "YES" : "no");
            telemetry.addData("Feeder (Square)", feeding ? "FEED" : "rest");

            // Auto-aim status
            if (aiming) {
                if (goal != null) {
                    telemetry.addData("Auto-aim (Circle)",
                            aimLocked ? "LOCKED" : String.format("turning %.1f deg", aimBearing));
                } else {
                    telemetry.addData("Auto-aim (Circle)",
                            "searching for our HIVE CELL");
                }
            } else {
                telemetry.addData("Auto-aim (Circle)",
                        visionReady ? "ready (hold Circle)" : "camera off");
            }
            telemetry.update();
        }

        robot.stop();
        if (visionReady) {
            vision.close();
        }
    }

    /** The higher of our two CELLS that the camera can see, or null. */
    private AprilTagClusterDetection upwardCell() {
        AprilTagClusterDetection audience = vision.getCell(redAlliance, true);
        AprilTagClusterDetection scoring = vision.getCell(redAlliance, false);
        if (audience == null) return scoring;
        if (scoring == null) return audience;
        return audience.ftcPose.z > scoring.ftcPose.z ? audience : scoring;
    }

    private static double shape(double value) {
        if (Math.abs(value) < STICK_DEADBAND) {
            return 0.0;
        }
        return Math.copySign(value * value, value);
    }
}
