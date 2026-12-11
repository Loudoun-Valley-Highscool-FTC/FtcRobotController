package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/**
 * VisionManager: Handles FTC VisionPortal and AprilTag pose detection.
 * Provides target distance (feet) and bearing angle (degrees) for auto-alignment and shooting.
 */
public class VisionManager {

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;
    private static final String WEBCAM_NAME = "Webcam 1";

    public void init(HardwareMap hardwareMap) {
        try {
            aprilTagProcessor = AprilTagProcessor.easyCreateWithDefaults();
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, WEBCAM_NAME))
                    .addProcessor(aprilTagProcessor)
                    .build();
        } catch (Exception e) {
            //camera is not connected/configured in hardwaremap
            visionPortal = null;
            aprilTagProcessor = null;
        }
    }

    public boolean hasTarget() {
        if (aprilTagProcessor == null) return false;
        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        return detections != null && !detections.isEmpty();
    }

    public double getAprilTagDistanceFeet() {
        if (!hasTarget()) return 5.0; //default ft
        AprilTagDetection target = aprilTagProcessor.getDetections().get(0);
        if (target.ftcPose != null) {
            return target.ftcPose.range / 12.0; //convert
        }
        return 5.0;
    }

    public double getAprilTagBearingDegrees() {
        if (!hasTarget()) return 0.0;
        AprilTagDetection target = aprilTagProcessor.getDetections().get(0);
        if (target.ftcPose != null) {
            return target.ftcPose.bearing; //bearing angle degrees
        }
        return 0.0;
    }

    public void stop() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
