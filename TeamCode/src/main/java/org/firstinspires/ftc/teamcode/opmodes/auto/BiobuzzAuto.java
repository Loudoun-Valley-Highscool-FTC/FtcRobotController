package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.vision.RobotVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

/**
 * BIOBUZZ autonomous (30 seconds).
 *
 * AUTO points: LEAVE (stop touching the wall) = 3, PARK (partly in your LOADING ZONE) = 5,
 * HIVE TIP = 20.
 *
 * Start position: BACK of the robot touching the perimeter wall, on your alliance's side,
 * not in the LOADING ZONE, holding 4 POLLEN. The field is the same for red and blue after a
 * 180 degree rotation, so the same routes work for both if you start in the matching spot.
 *
 * Pick options on gamepad1 after INIT:
 *   D-pad left/right : routine        X : blue alliance     B : red alliance
 *   D-pad up/down    : start delay    Y : camera aim on/off
 *
 * TUNE BEFORE USING IN A MATCH: the drive is timed (no encoders), so every time in the
 * ROUTE tables below is a starting guess. Run it on the field, then change one number at a
 * time. Use a charged battery, because timed driving changes with battery voltage.
 */
@Autonomous(name = "BIOBUZZ Auto", group = "Autonomous", preselectTeleOp = "Basic TeleOp")
public class BiobuzzAuto extends LinearOpMode {

    private enum Routine { LEAVE_ONLY, LEAVE_AND_PARK, LEAVE_AND_SHOOT, SHOOT_AND_PARK }

    private enum Move { DRIVE, TURN }

    /** One timed movement. DRIVE: + is forward. TURN: + is right. */
    private static class Step {
        final Move move;
        final double power;
        final double seconds;

        Step(Move move, double power, double seconds) {
            this.move = move;
            this.power = power;
            this.seconds = seconds;
        }
    }

    // ---------------- ROUTES: tune these on the field ----------------
    private static final Step[] ROUTE_LEAVE = {
            new Step(Move.DRIVE, 0.4, 0.6),
    };
    private static final Step[] ROUTE_START_TO_PARK = {
            new Step(Move.DRIVE, 0.4, 0.6),
            new Step(Move.TURN, -0.4, 0.5),
            new Step(Move.DRIVE, 0.4, 1.5),
    };
    private static final Step[] ROUTE_START_TO_SHOT = {
            new Step(Move.DRIVE, 0.4, 1.0),
            new Step(Move.TURN, 0.4, 0.4),
    };
    private static final Step[] ROUTE_SHOT_TO_PARK = {
            new Step(Move.TURN, -0.4, 0.8),
            new Step(Move.DRIVE, 0.4, 1.5),
    };

    // ---------------- Shooting ----------------
    private static final int    FEED_PULSES       = 4;     // one per preloaded POLLEN
    private static final double FEED_SECONDS      = 0.4;
    private static final double FEED_GAP_SECONDS  = 0.3;
    private static final double SPINUP_TIMEOUT    = 2.5;
    private static final double STOP_SHOOTING_AT  = 22.0;  // leaves time to park
    private static final boolean INTAKE_WHILE_FEEDING = true;

    // ---------------- Camera aim (same values as Denver TeleOp) ----------------
    private static final double AIM_KP        = 0.025;
    private static final double AIM_MIN_POWER = 0.12;
    private static final double AIM_MAX_POWER = 0.35;
    private static final double AIM_TOLERANCE = 1.5;       // degrees
    private static final double AIM_TIMEOUT   = 2.0;

    private static final double SETTLE_SECONDS = 0.15;

    private final RobotHardware robot = new RobotHardware(this);
    private final RobotVision vision = new RobotVision(this);
    private final ElapsedTime autoClock = new ElapsedTime();

    private Routine routine = Routine.LEAVE_ONLY; // safest choice if nothing is selected
    private boolean redAlliance = true;
    private boolean useCameraAim = false;         // turn on after testing the camera
    private boolean visionReady = false;
    private int startDelay = 0;

    @Override
    public void runOpMode() {
        robot.init();
        robot.closeServos();

        try {
            vision.init();
            visionReady = true;
        } catch (Exception e) {
            visionReady = false; // no camera: everything except aiming still works
        }

        while (opModeInInit()) {
            chooseOptions();
        }
        waitForStart();
        autoClock.reset();

        if (opModeIsActive()) {
            pause(startDelay);
            run(routine);
        }

        robot.stop();
        if (visionReady) {
            vision.close();
        }
    }

    private void chooseOptions() {
        Routine[] all = Routine.values();
        if (gamepad1.dpadRightWasPressed()) {
            routine = all[(routine.ordinal() + 1) % all.length];
        }
        if (gamepad1.dpadLeftWasPressed()) {
            routine = all[(routine.ordinal() + all.length - 1) % all.length];
        }
        if (gamepad1.dpadUpWasPressed())   startDelay = Math.min(10, startDelay + 1);
        if (gamepad1.dpadDownWasPressed()) startDelay = Math.max(0, startDelay - 1);
        if (gamepad1.xWasPressed()) redAlliance = false;
        if (gamepad1.bWasPressed()) redAlliance = true;
        if (gamepad1.yWasPressed()) useCameraAim = !useCameraAim;

        telemetry.addData("Routine (dpad left/right)", routine);
        telemetry.addData("Alliance (X blue, B red)", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Start delay (dpad up/down)", "%d s", startDelay);
        telemetry.addData("Camera aim (Y)", !visionReady ? "no camera" : useCameraAim ? "ON" : "off");
        telemetry.update();
        sleep(20);
    }

    private void run(Routine selected) {
        switch (selected) {
            case LEAVE_ONLY:
                follow(ROUTE_LEAVE);
                break;
            case LEAVE_AND_PARK:
                follow(ROUTE_START_TO_PARK);
                break;
            case LEAVE_AND_SHOOT:
                follow(ROUTE_START_TO_SHOT);
                shootPreloads();
                break;
            case SHOOT_AND_PARK:
                follow(ROUTE_START_TO_SHOT);
                shootPreloads();
                follow(ROUTE_SHOT_TO_PARK);
                break;
        }
    }

    private void follow(Step[] route) {
        for (Step step : route) {
            ElapsedTime timer = new ElapsedTime();
            // arcadeDrive ramps the power up, so it must be called over and over.
            while (opModeIsActive() && timer.seconds() < step.seconds) {
                if (step.move == Move.DRIVE) {
                    robot.arcadeDrive(step.power, 0);
                } else {
                    robot.pointTurn(step.power);
                }
                telemetry.addData("Moving", "%s %.2f", step.move, step.power);
                telemetry.update();
                sleep(10);
            }
            robot.pointTurn(0); // stop both wheels and reset the ramp
            pause(SETTLE_SECONDS);
        }
    }

    private void shootPreloads() {
        robot.Shoot(true);
        if (useCameraAim && visionReady) {
            aimAtCell();
        }

        for (int shot = 1; shot <= FEED_PULSES; shot++) {
            waitForLauncher();
            if (!opModeIsActive() || autoClock.seconds() > STOP_SHOOTING_AT) {
                break;
            }
            if (INTAKE_WHILE_FEEDING) robot.setIntakePower(RobotHardware.INTAKE_POWER);
            robot.feed(true);
            pause(FEED_SECONDS);
            robot.feed(false);
            robot.setIntakePower(0);
            pause(FEED_GAP_SECONDS);
        }

        robot.Shoot(false);
    }

    /** Waits for the flywheel to reach speed; gives up after a timeout so we never get stuck. */
    private void waitForLauncher() {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && !robot.launcherAtSpeed() && timer.seconds() < SPINUP_TIMEOUT) {
            telemetry.addData("Launcher", "%.0f / %.0f t/s",
                    robot.getLauncherVelocity(), robot.getLauncherSetVelocity());
            telemetry.update();
            sleep(10);
        }
    }

    /** Turns to face the upward CELL. Assumes the camera faces the same way as the launcher. */
    private void aimAtCell() {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < AIM_TIMEOUT) {
            AprilTagClusterDetection cell = vision.getUpwardCell(redAlliance);
            if (cell == null) {
                robot.pointTurn(0);
            } else {
                double bearing = cell.ftcPose.bearing; // positive = target is to the left
                if (Math.abs(bearing) <= AIM_TOLERANCE) {
                    break;
                }
                double power = Math.min(AIM_MAX_POWER,
                        Math.max(AIM_MIN_POWER, Math.abs(AIM_KP * bearing)));
                robot.pointTurn(-Math.copySign(power, bearing));
            }
            sleep(10);
        }
        robot.pointTurn(0);
    }

    private void pause(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            sleep(10);
        }
    }
}
