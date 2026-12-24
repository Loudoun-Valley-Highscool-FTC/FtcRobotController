package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

/**
 * Wraps the FTC SDK {@link VisionPortal} and {@link AprilTagProcessor} so op modes
 * can get AprilTag detections without touching the camera plumbing.
 *
 * Usage:
 * <pre>
 *     RobotVision vision = new RobotVision(this);
 *     vision.init();                       // opens the camera
 *     ...
 *     AprilTagDetection tag = vision.getTag(20);   // find tag id 20, or null
 *     vision.close();                      // release the camera when done
 * </pre>
 *
 * The webcam must be named {@link RobotHardware#WEBCAM_NAME} ("Webcam 1") in the
 * robot configuration on the Driver Hub / Robot Controller.
 */
public class RobotVision {

    private final LinearOpMode opMode;

    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    public RobotVision(LinearOpMode opMode) {
        this.opMode = opMode;
    }

    /** Builds the AprilTag processor and opens the webcam stream. */
    public void init() {
        HardwareMap hardwareMap = opMode.hardwareMap;

        // Decodes the standard FTC season tag family. The processor reports each
        // tag's id plus its pose (range, bearing, yaw) when the tag size and
        // camera calibration are known to the SDK.
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagOutline(true)
                .setDrawTagID(true)
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, RobotHardware.WEBCAM_NAME))
                .addProcessor(aprilTag)
                .build();
    }

    /** All AprilTags currently in view (may be empty). */
    public List<AprilTagDetection> getDetections() {
        if (aprilTag == null) {
            return new ArrayList<>();
        }
        return aprilTag.getDetections();
    }

    /**
     * The detection for a specific single tag id, or {@code null} if that tag is not
     * currently in view. BIOBUZZ HIVE tags are clusters: use {@link #getUpwardCell}.
     */
    public AprilTagSingleDetection getTag(int id) {
        for (AprilTagDetection detection : getDetections()) {
            if (detection instanceof AprilTagSingleDetection
                    && ((AprilTagSingleDetection) detection).id == id) {
                return (AprilTagSingleDetection) detection;
            }
        }
        return null;
    }

    /**
     * The highest visible HIVE CELL of our alliance (the upward one when both are in
     * view), or {@code null} if neither is visible.
     */
    public AprilTagClusterDetection getUpwardCell(boolean redAlliance) {
        String colour = redAlliance ? "RED" : "BLUE";
        AprilTagClusterDetection best = null;
        for (AprilTagDetection detection : getDetections()) {
            if (!(detection instanceof AprilTagClusterDetection) || detection.ftcPose == null) {
                continue;
            }
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata.shortName.startsWith(colour)
                    && (best == null || cluster.ftcPose.z > best.ftcPose.z)) {
                best = cluster;
            }
        }
        return best;
    }

    /** True once the camera is actively streaming frames. */
    public boolean isStreaming() {
        return visionPortal != null
                && visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING;
    }

    /** Stops streaming to save CPU/battery without tearing the portal down. */
    public void stopStreaming() {
        if (visionPortal != null) {
            visionPortal.stopStreaming();
        }
    }

    /** Resumes streaming after {@link #stopStreaming()}. */
    public void resumeStreaming() {
        if (visionPortal != null) {
            visionPortal.resumeStreaming();
        }
    }

    /** Releases the camera. Call this before the op mode ends. */
    public void close() {
        if (visionPortal != null) {
            visionPortal.close();
            visionPortal = null;
        }
    }
}
