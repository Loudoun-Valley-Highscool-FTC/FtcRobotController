package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.vision.RobotVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

/**
 * Opens the webcam and reports every AprilTag it sees. Use this to confirm the
 * camera is configured ("Webcam 1") and that tags are being detected before
 * wiring vision into autonomous or teleop.
 *
 * Point the camera at a printed FTC AprilTag and watch the telemetry. If a tag's
 * pose is populated (range/bearing/yaw), the SDK knows the tag's size and the
 * camera's calibration; otherwise only the id and pixel center are shown.
 */
@TeleOp(name = "AprilTag Test", group = "Test")
public class AprilTagTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        RobotVision vision = new RobotVision(this);
        vision.init();

        telemetry.addLine("Camera initializing... press PLAY once streaming.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            telemetry.addData("Streaming", vision.isStreaming() ? "YES" : "no");

            List<AprilTagDetection> detections = vision.getDetections();
            telemetry.addData("Tags visible", detections.size());
            telemetry.addLine();

            for (AprilTagDetection detection : detections) {
                if (detection.metadata != null) {
                    telemetry.addLine(String.format(
                            "ID %d (%s)", detection.id, detection.metadata.name));
                    telemetry.addLine(String.format(
                            "  range %.1f in  bearing %.1f deg  yaw %.1f deg",
                            detection.ftcPose.range,
                            detection.ftcPose.bearing,
                            detection.ftcPose.yaw));
                    telemetry.addLine(String.format(
                            "  XYZ  %.1f  %.1f  %.1f (in)",
                            detection.ftcPose.x,
                            detection.ftcPose.y,
                            detection.ftcPose.z));
                } else {
                    telemetry.addLine(String.format(
                            "ID %d (unknown tag) center %.0f,%.0f px",
                            detection.id,
                            detection.center.x,
                            detection.center.y));
                }
            }

            telemetry.update();
            sleep(20);
        }

        vision.close();
    }
}
