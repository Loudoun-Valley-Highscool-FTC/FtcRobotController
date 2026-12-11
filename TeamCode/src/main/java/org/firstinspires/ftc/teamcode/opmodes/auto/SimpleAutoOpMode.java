package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.path.Position2D;
import org.firstinspires.ftc.teamcode.path.RoMap;

import java.util.List;

// auto opmode: gets 4 balls, turns to center (0,0), finds apriltag to shoot, and returns home
@Autonomous(name = "Simple Auto OpMode", group = "Autonomous")
public class SimpleAutoOpMode extends LinearOpMode {

    private final RobotHardware robot = new RobotHardware(this);
    
    // 12x12 field starting at (-6,-6)
    private final Position2D homePos = new Position2D(-6.0, -6.0, 0.0);
    private final Position2D centerPos = new Position2D(0.0, 0.0, 0.0);
    private final RoMap map = new RoMap(12.0, homePos);

    private static final int MAX_BALLS = 4;
    private static final double SHOOT_DIST = 5.0; // calibrated shoot distance

    @Override
    public void runOpMode() {
        robot.init();
        waitForStart();

        // 1. get 4 balls
        getBalls(MAX_BALLS);

        // 2. turn center and shoot
        turnCenterAndShoot();

        // 3. go home
        goHome();
    }

    // finds balls using camera, centers them, and drives to intake
    private void getBalls(int target) {
        int count = 0;

        while (opModeIsActive() && count < target) {
            double ballDist = robot.detectTargetDistanceCV();
            double ballAngle = 0.0; // centered in camera view

            // center ball in camera view
            while (opModeIsActive() && !robot.autoAlignToHeading(ballAngle, 2.0)) {
                sleep(20);
            }

            // intake and drive to ball
            robot.setIntakePower(RobotHardware.INTAKE_POWER);

            double speed = 0.4;
            double time = ballDist / 2.0;
            map.updatePosition(ballAngle, speed, time, true);
            robot.arcadeDrive(speed, 0.0);
            sleep((long) (time * 1000));

            robot.stop();
            count++;
        }
    }

    // turns to center, checks apriltag, calculates shot or drives to calibrated distance
    private void turnCenterAndShoot() {
        Position2D cur = map.getCurrentPosition();
        double centerAngle = cur.angleTo(centerPos);

        // turn to center (0,0)
        while (opModeIsActive() && !robot.autoAlignToHeading(centerAngle, 2.0)) {
            sleep(20);
        }

        // check apriltag
        double tagDist = robot.detectTargetDistanceCV();

        if (tagDist > 0.1 && tagDist <= 10.0) {
            // apriltag found: calculate arc power
            robot.shootFromDistance(tagDist);
        } else {
            // apriltag not found: drive to 5ft distance and shoot calibrated power
            double distToCenter = cur.distanceTo(centerPos);
            if (distToCenter > SHOOT_DIST) {
                double driveDist = distToCenter - SHOOT_DIST;
                double time = driveDist;
                map.updatePosition(centerAngle, 0.5, time, true);
                robot.arcadeDrive(0.5, 0.0);
                sleep((long) (time * 1000));
                robot.stop();
            }
            robot.calcShoot(0.85);
            robot.shoot(true);
        }

        // feed all 4 balls
        for (int i = 0; i < MAX_BALLS; i++) {
            robot.feed(true);
            sleep(800);
            robot.feed(false);
            sleep(400);
        }

        robot.stop();
    }

    // calculates direct route home to (-6,-6) and drives back
    private void goHome() {
        List<RoMap.MovementStep> steps = map.calculateDirectRoute(0.5);

        for (RoMap.MovementStep step : steps) {
            double start = getRuntime();
            while (opModeIsActive() && (getRuntime() - start) < step.timeSeconds) {
                robot.arcadeDrive(step.speed, 0.0);
            }
            robot.stop();
        }

        map.updatePosition(-6.0, -6.0, 0.0);
    }
}
