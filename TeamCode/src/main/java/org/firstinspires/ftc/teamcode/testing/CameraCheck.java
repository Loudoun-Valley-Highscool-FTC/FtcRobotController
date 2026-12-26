package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.vision.HiveMath;
import org.firstinspires.ftc.teamcode.vision.HiveReader;
import org.firstinspires.ftc.teamcode.vision.RobotVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

/**
 * Run before every match: is the camera working, and does it read the HIVE correctly?
 * Put the robot on the HOME spot, facing our HIVE.
 *
 *   X blue / B red, A = which side of the HIVE the robot is on.
 *   Calibrating: first measure the lens height and enter it in HiveReader. Then, with the
 *   near CELL up press D-pad up (or with it down, D-pad down). Put the camera angle shown
 *   into HiveReader.CAMERA_PITCH_DEGREES.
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
        double measuredPitch = Double.NaN;

        // Works during INIT too, so it can be checked without pressing START.
        while (opModeInInit() || opModeIsActive()) {
            if (gamepad1.xWasPressed()) red = false;
            if (gamepad1.bWasPressed()) red = true;
            if (gamepad1.aWasPressed()) audienceSide = !audienceSide;

            double near = hive.cellHeight(red, audienceSide);
            double far = hive.cellHeight(red, !audienceSide);
            AprilTagClusterDetection cell = vision.getCell(red, audienceSide);
            boolean up = gamepad1.dpadUpWasPressed();
            boolean down = gamepad1.dpadDownWasPressed();
            if (cell != null && (up || down)) {
                measuredPitch = HiveMath.pitchFromKnownHeight(HiveReader.CAMERA_HEIGHT_INCHES,
                        up ? HiveReader.CELL_UP_CENTER_INCHES : HiveReader.CELL_DOWN_CENTER_INCHES,
                        cell.ftcPose.y, cell.ftcPose.z);
            }

            telemetry.addData("Camera", vision.isStreaming() ? "STREAMING" : "NOT streaming");
            telemetry.addData("FPS", "%.0f", vision.getFps());
            telemetry.addData("Looking for", "%s, robot on %s side",
                    red ? "RED" : "BLUE", audienceSide ? "AUDIENCE" : "SCORING");
            telemetry.addData("Tags / clusters seen", vision.getDetections().size());
            telemetry.addData("Near CELL height", describe(near));
            telemetry.addData("Far CELL height", describe(far));
            telemetry.addData("VERDICT", hive.look(red, audienceSide));
            telemetry.addData("Camera angle (D-pad up/down)", Double.isNaN(measuredPitch)
                    ? "not measured" : String.format("%.1f degrees", measuredPitch));
            telemetry.update();
            sleep(30);
        }
        vision.close();
    }

    private static String describe(double height) {
        return Double.isNaN(height) ? "not seen" : String.format("%.1f in", height);
    }
}
