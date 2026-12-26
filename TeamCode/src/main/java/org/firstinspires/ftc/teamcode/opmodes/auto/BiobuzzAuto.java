package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.ShotTable;
import org.firstinspires.ftc.teamcode.vision.HiveMath;
import org.firstinspires.ftc.teamcode.vision.HiveReader;
import org.firstinspires.ftc.teamcode.vision.RobotVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

/**
 * BIOBUZZ autonomous (30 seconds), following the team 38161 game plan:
 *
 *   1. Leave the wall and drive under the HIVE on our side ("HOME").
 *   2. Read the AprilTags. If the CELL on this side is up, shoot. If it is tipped down
 *      towards us, drive to the other side of the HIVE and shoot from there.
 *   3. Collect POLLEN from the bottom of a FLOWER, shoot from the other side, go HOME.
 *   4. Pick up floor POLLEN, optionally shoot it, then end at the start (or PARK).
 *
 * AUTO points: LEAVE = 3, PARK (partly in your LOADING ZONE) = 5, HIVE TIP = 20.
 * The start position does not count as PARK.
 *
 * Start position: BACK of the robot touching the perimeter wall, on your alliance's side,
 * not in the LOADING ZONE, holding 4 POLLEN.
 *
 * Pick options on gamepad1 after INIT:
 *   D-pad left/right : how much of the plan     X : blue alliance   B : red alliance
 *   D-pad up/down    : start delay              A : which side of the HIVE we start on
 *   Left bumper      : end at START or PARK     Y : camera on/off
 *   Right bumper     : shoot the floor POLLEN or keep it
 *   Left trigger     : gyro on/off              Right trigger : drive encoders on/off
 *
 * TUNE BEFORE USING IN A MATCH: run "Drive Calibration" first (see AutoDrive), then check
 * the inches and degrees in the ROUTE tables one stage at a time, in order. Turn the gyro
 * and encoders on only after that op mode shows they read correctly. A stage is skipped if there is not enough time left to finish it.
 */
@Autonomous(name = "BIOBUZZ Auto", group = "Autonomous")
public class BiobuzzAuto extends LinearOpMode {

    private enum Routine { LEAVE_ONLY, LEAVE_AND_PARK, FIRST_SHOT, FLOWER_CYCLE, FULL_PLAN }

    private enum Move { DRIVE, TURN }

    /** One movement. DRIVE: inches, + is forward. TURN: degrees, + is right. */
    private static class Step {
        final Move move;
        final double amount;
        final double power;

        Step(Move move, double amount, double power) {
            this.move = move;
            this.amount = amount;
            this.power = power;
        }
    }

    private static Step drive(double inches) {
        return new Step(Move.DRIVE, inches, AutoDrive.CALIBRATION_POWER);
    }

    private static Step slowDrive(double inches) {
        return new Step(Move.DRIVE, inches, 0.25);
    }

    private static Step turn(double degrees) {
        return new Step(Move.TURN, degrees, AutoDrive.CALIBRATION_POWER);
    }

    // ---------------- ROUTES: check these on the field ----------------
    private static final Step[] ROUTE_LEAVE = { drive(14) };
    private static final Step[] ROUTE_START_TO_PARK = { drive(14), turn(-90), drive(36) };

    // HOME is under the HIVE on the side we start on, facing the CELL.
    // Routes are also driven backwards to return, so only one direction needs tuning.
    private static final Step[] ROUTE_START_TO_HOME = { drive(24), turn(90) };
    // Around to the other side of the HIVE, ending facing the other CELL.
    private static final Step[] ROUTE_HOME_TO_OTHER = {
            turn(-90), drive(24), turn(90), drive(36), turn(90), drive(24), turn(90),
    };
    // Ends just short of the FLOWER, intake facing it.
    private static final Step[] ROUTE_HOME_TO_FLOWER = { turn(-90), drive(20) };
    private static final Step[] ROUTE_COLLECT_FLOWER = { slowDrive(8) };
    private static final Step[] ROUTE_FLOWER_TO_OTHER = { drive(-10), turn(180), drive(30) };
    private static final Step[] ROUTE_FLOOR_SWEEP = { turn(90), slowDrive(20) };
    private static final Step[] ROUTE_HOME_TO_START = { turn(-90), drive(-24) };
    private static final Step[] ROUTE_HOME_TO_PARK = { turn(-180), drive(36) };

    private static final double LOOK_TIMEOUT = 1.5;
    private static final double SHOOT_ESTIMATE = 4.0;   // seconds for one round of shots
    private static final double AUTO_SECONDS = 30.0;
    private static final double SETTLE_SECONDS = 0.15;

    // ---------------- Shooting ----------------
    private static final int    FEED_PULSES       = 4;     // one per preloaded POLLEN
    private static final double FEED_SECONDS      = 0.4;
    private static final double FEED_GAP_SECONDS  = 0.3;
    private static final double SPINUP_TIMEOUT    = 2.5;
    private static final boolean INTAKE_WHILE_FEEDING = true;

    // ---------------- Camera aim (same values as Denver TeleOp) ----------------
    private static final double AIM_KP        = 0.025;
    private static final double AIM_MIN_POWER = 0.12;
    private static final double AIM_MAX_POWER = 0.35;
    private static final double AIM_TOLERANCE = 1.5;       // degrees
    private static final double AIM_TIMEOUT   = 2.0;

    /** Remembered so TeleOp can aim at the right alliance without asking again. */
    public static boolean lastAllianceRed = true;

    private final RobotHardware robot = new RobotHardware(this);
    private final RobotVision vision = new RobotVision(this);
    private final HiveReader hive = new HiveReader(this, vision);
    private final AutoDrive autoDrive = new AutoDrive(this, robot);
    private final ElapsedTime autoClock = new ElapsedTime();

    private Routine routine = Routine.LEAVE_ONLY; // safest choice if nothing is selected
    private boolean redAlliance = true;
    private boolean useCamera = false;            // turn on after testing the camera
    private boolean startAudienceSide = true;     // which side of the HIVE we start on
    private boolean endInPark = false;            // false = return to start (the game plan)
    private boolean shootFloorPollen = true;
    private boolean atHome = true;                // which side of the HIVE we are on
    private boolean visionReady = false;
    private int startDelay = 0;

    @Override
    public void runOpMode() {
        robot.init();
        robot.closeServos();
        autoDrive.init();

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
        autoDrive.resetHeading();
        lastAllianceRed = redAlliance;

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
        if (gamepad1.yWasPressed()) useCamera = !useCamera;
        if (gamepad1.aWasPressed()) startAudienceSide = !startAudienceSide;
        if (gamepad1.leftBumperWasPressed()) endInPark = !endInPark;
        if (gamepad1.rightBumperWasPressed()) shootFloorPollen = !shootFloorPollen;

        if (gamepad1.leftTriggerWasPressed()) autoDrive.useGyro = !autoDrive.useGyro;
        if (gamepad1.rightTriggerWasPressed()) autoDrive.useEncoders = !autoDrive.useEncoders;

        telemetry.addData("Plan (dpad left/right)", routine);
        telemetry.addData("Alliance (X blue, B red)", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Start delay (dpad up/down)", "%d s", startDelay);
        telemetry.addData("Camera (Y)", !visionReady ? "no camera" : useCamera ? "ON" : "off");
        if (visionReady) {
            // Live check before the match: is the camera working, and what does it see?
            telemetry.addData("Camera check", "%.0f fps, %d seen, %s", vision.getFps(),
                    vision.getDetections().size(), hive.look(redAlliance, startAudienceSide));
        }
        telemetry.addData("Start side (A)", startAudienceSide ? "AUDIENCE" : "SCORING TABLE");
        telemetry.addData("End at (left bumper)", endInPark ? "PARK" : "START");
        telemetry.addData("Floor POLLEN (right bumper)", shootFloorPollen ? "shoot" : "keep");
        telemetry.addData("Gyro (left trigger)",
                !autoDrive.hasGyro() ? "not found" : autoDrive.useGyro ? "ON" : "off");
        telemetry.addData("Encoders (right trigger)", autoDrive.useEncoders ? "ON" : "off");
        telemetry.update();
        sleep(20);
    }

    private void run(Routine selected) {
        if (selected == Routine.LEAVE_ONLY) {
            follow(ROUTE_LEAVE);
            return;
        }
        if (selected == Routine.LEAVE_AND_PARK) {
            follow(ROUTE_START_TO_PARK);
            return;
        }

        // Steps 1 and 2: go under the HIVE and shoot the preloads.
        robot.Shoot(true); // spin up on the way
        follow(ROUTE_START_TO_HOME);
        shootAtUpwardCell();
        goHome();

        // Step 3: FLOWER, then shoot from the other side.
        double flowerCycle = seconds(ROUTE_HOME_TO_FLOWER) + seconds(ROUTE_COLLECT_FLOWER)
                + seconds(ROUTE_FLOWER_TO_OTHER) + SHOOT_ESTIMATE + seconds(ROUTE_HOME_TO_OTHER);
        if (selected != Routine.FIRST_SHOT && haveTimeFor(flowerCycle)) {
            follow(ROUTE_HOME_TO_FLOWER);
            robot.setIntakePower(RobotHardware.INTAKE_POWER);
            follow(ROUTE_COLLECT_FLOWER);
            robot.Shoot(true);
            follow(ROUTE_FLOWER_TO_OTHER);
            robot.setIntakePower(0);
            atHome = false;
            shootAtUpwardCell();
            goHome();
        }

        // Step 4: floor POLLEN. If there is no time to shoot it, still collect it.
        double sweep = 2 * seconds(ROUTE_FLOOR_SWEEP);
        if (selected == Routine.FULL_PLAN && haveTimeFor(sweep)) {
            boolean shootIt = shootFloorPollen && haveTimeFor(sweep + SHOOT_ESTIMATE);
            robot.setIntakePower(RobotHardware.INTAKE_POWER);
            follow(ROUTE_FLOOR_SWEEP);
            follow(reversed(ROUTE_FLOOR_SWEEP));
            robot.setIntakePower(0);
            if (shootIt) {
                shootAtUpwardCell();
                goHome();
            }
        }

        follow(endRoute());
    }

    private Step[] endRoute() {
        return endInPark ? ROUTE_HOME_TO_PARK : ROUTE_HOME_TO_START;
    }

    private boolean haveTimeFor(double stageSeconds) {
        return autoClock.seconds() + stageSeconds + seconds(endRoute()) < AUTO_SECONDS;
    }

    private static double seconds(Step[] route) {
        double total = 0;
        for (Step step : route) {
            total += SETTLE_SECONDS + (step.move == Move.DRIVE
                    ? AutoDrive.driveSeconds(step.amount, step.power)
                    : AutoDrive.turnSeconds(step.amount, step.power));
        }
        return total;
    }

    private static Step[] reversed(Step[] route) {
        Step[] back = new Step[route.length];
        for (int i = 0; i < route.length; i++) {
            Step step = route[route.length - 1 - i];
            back[i] = new Step(step.move, -step.amount, step.power);
        }
        return back;
    }

    private void goHome() {
        if (!atHome) {
            follow(reversed(ROUTE_HOME_TO_OTHER));
            atHome = true;
        }
    }

    /** Switches sides of the HIVE if the CELL on this side is down, then shoots. */
    private void shootAtUpwardCell() {
        if (useCamera && visionReady && !cellOnThisSideIsUp()) {
            int trips = atHome ? 2 : 1; // from HOME we also have to drive back
            if (!haveTimeFor(trips * seconds(ROUTE_HOME_TO_OTHER) + SHOOT_ESTIMATE)) {
                robot.Shoot(false);
                return;
            }
            follow(atHome ? ROUTE_HOME_TO_OTHER : reversed(ROUTE_HOME_TO_OTHER));
            atHome = !atHome;
        }
        shoot();
    }

    /** If the camera cannot tell, assumes this side is up and shoots from here. */
    private boolean cellOnThisSideIsUp() {
        boolean onAudienceSide = atHome == startAudienceSide;
        HiveMath.Tilt tilt = hive.read(redAlliance, onAudienceSide, LOOK_TIMEOUT);
        telemetry.addData("HIVE", tilt);
        telemetry.update();
        return tilt != HiveMath.Tilt.NEAR_CELL_DOWN;
    }

    private void follow(Step[] route) {
        for (Step step : route) {
            if (!opModeIsActive()) return;
            telemetry.addData("Moving", "%s %.0f", step.move, step.amount);
            telemetry.update();
            if (step.move == Move.DRIVE) {
                autoDrive.drive(step.amount, step.power);
            } else {
                autoDrive.turn(step.amount, step.power);
            }
        }
    }

    private void shoot() {
        robot.Shoot(true);
        double aimTurn = useCamera && visionReady ? aimAtCell() : 0;
        robot.Shoot(true); // apply the speed chosen from the distance

        // Stop early enough to get back and finish.
        double reserve = seconds(endRoute()) + (atHome ? 0 : seconds(ROUTE_HOME_TO_OTHER));
        for (int shot = 1; shot <= FEED_PULSES; shot++) {
            waitForLauncher();
            if (!opModeIsActive() || autoClock.seconds() > AUTO_SECONDS - reserve) {
                break;
            }
            // Shows on the Driver Station, to match a missed shot with its speed.
            telemetry.addData("Shot " + shot + " speed", "%.0f", robot.getLauncherVelocity());
            telemetry.update();
            if (INTAKE_WHILE_FEEDING) robot.setIntakePower(RobotHardware.INTAKE_POWER);
            robot.feed(true);
            pause(FEED_SECONDS);
            robot.feed(false);
            robot.setIntakePower(0);
            pause(FEED_GAP_SECONDS);
        }

        robot.Shoot(false);
        undoTurn(aimTurn);
    }

    /** Turns back after aiming so the next route starts at the right heading. */
    private void undoTurn(double turn) {
        if (autoDrive.useGyro && autoDrive.hasGyro()) {
            autoDrive.correctHeading();
        } else if (turn != 0) {
            double seconds = Math.abs(turn) / AIM_MIN_POWER;
            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && timer.seconds() < seconds) {
                robot.pointTurn(-Math.copySign(AIM_MIN_POWER, turn));
                sleep(10);
            }
            robot.pointTurn(0);
        }
    }

    /** Waits for the flywheel to reach speed; gives up after a timeout so we never get stuck. */
    private void waitForLauncher() {
        ElapsedTime timer = new ElapsedTime();
        robot.restartSteadyCheck();
        while (opModeIsActive() && !robot.launcherAtSpeed() && timer.seconds() < SPINUP_TIMEOUT) {
            telemetry.addData("Launcher", "%.0f / %.0f t/s",
                    robot.getLauncherVelocity(), robot.getLauncherSetVelocity());
            telemetry.update();
            sleep(10);
        }
    }

    /**
     * Turns to face the CELL on this side. Assumes the camera faces the same way as the
     * launcher. Returns how far it turned (power x seconds).
     */
    private double aimAtCell() {
        boolean onAudienceSide = atHome == startAudienceSide;
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime loop = new ElapsedTime();
        double applied = 0;
        double turned = 0;
        while (opModeIsActive() && timer.seconds() < AIM_TIMEOUT) {
            turned += applied * loop.seconds();
            loop.reset();
            AprilTagClusterDetection cell = vision.getCell(redAlliance, onAudienceSide);
            if (cell == null) {
                applied = 0;
            } else {
                if (ShotTable.ENABLED) {
                    robot.setLauncherTargetVelocity(ShotTable.velocityFor(cell.ftcPose.range));
                }
                double bearing = cell.ftcPose.bearing; // positive = target is to the left
                if (Math.abs(bearing) <= AIM_TOLERANCE) {
                    robot.Shoot(true); // apply the speed for this distance
                    break;
                }
                double power = Math.min(AIM_MAX_POWER,
                        Math.max(AIM_MIN_POWER, Math.abs(AIM_KP * bearing)));
                applied = -Math.copySign(power, bearing);
            }
            robot.pointTurn(applied);
            sleep(10);
        }
        turned += applied * loop.seconds();
        robot.pointTurn(0);
        return turned;
    }

    private void pause(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            sleep(10);
        }
    }
}
