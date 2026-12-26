package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.vision.HiveReader;
import org.firstinspires.ftc.teamcode.vision.RobotVision;

/**
 * Run before every match: is the camera working, and does it read the HIVE correctly?
 * Put the robot on the HOME spot, facing our HIVE.
 *
 *   X blue / B red, A = which side of the HIVE the robot is on.
 *   Calibrating: with the near CELL up press D-pad up, with it down press D-pad down.
 *   Put the suggested value in HiveReader.CELL_UP_HEIGHT_INCHES.
 */
@TeleOp(name = "Camera Check", group = "Test")
public class CameraCheck extends LinearOpMode {

    @Override
    public void runOpMode() {
        RobotVision vision = new RobotVision(this);
        try {
            vision.init();
        } catch (Exception e) {
            telemetry.addLine("CAMERA NOT FOUND. Check the USB cable, and that the robot");
            telemetry.addLine("configuration names it \"Webcam 1\".");
            telemetry.update();
            waitForStart();
            while (opModeIsActive()) sleep(50);
            return;
        }
        HiveReader hive = new HiveReader(this, vision);

        boolean red = true;
        boolean audienceSide = true;
        double upHeight = Double.NaN;
        double downHeight = Double.NaN;

        // Works during INIT too, so it can be checked without pressing START.
        while (opModeInInit() || opModeIsActive()) {
            if (gamepad1.xWasPressed()) red = false;
            if (gamepad1.bWasPressed()) red = true;
            if (gamepad1.aWasPressed()) audienceSide = !audienceSide;

            double near = hive.cellHeight(red, audienceSide);
            double far = hive.cellHeight(red, !audienceSide);
            if (gamepad1.dpadUpWasPressed() && !Double.isNaN(near)) upHeight = near;
            if (gamepad1.dpadDownWasPressed() && !Double.isNaN(near)) downHeight = near;

            telemetry.addData("Camera", vision.isStreaming() ? "STREAMING" : "NOT streaming");
            telemetry.addData("FPS", "%.0f", vision.getFps());
            telemetry.addData("Looking for", "%s, robot on %s side",
                    red ? "RED" : "BLUE", audienceSide ? "AUDIENCE" : "SCORING");
            telemetry.addData("Tags / clusters seen", vision.getDetections().size());
            telemetry.addData("Near CELL height", describe(near));
            telemetry.addData("Far CELL height", describe(far));
            telemetry.addData("VERDICT", hive.look(red, audienceSide));
            telemetry.addData("Recorded up / down", "%s / %s",
                    describe(upHeight), describe(downHeight));
            if (!Double.isNaN(upHeight) && !Double.isNaN(downHeight)) {
                if (upHeight > downHeight) {
                    telemetry.addData("Suggested CELL_UP_HEIGHT_INCHES", "%.1f",
                            (upHeight + downHeight) / 2);
                } else {
                    telemetry.addLine("Up is not higher than down: check camera pitch/mounting");
                }
            }
            telemetry.update();
            sleep(30);
        }
        vision.close();
    }

    private static String describe(double height) {
        return Double.isNaN(height) ? "not seen" : String.format("%.1f in", height);
    }
}
