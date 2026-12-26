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
     * currently in view. BIOBUZZ HIVE tags are clusters: use {@link #getCell}.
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
     * One of our alliance's two HIVE CELLS (audience side or scoring table side), or
     * {@code null} if it is not currently in view.
     */
    public AprilTagClusterDetection getCell(boolean redAlliance, boolean audienceSide) {
        String name = (redAlliance ? "RED " : "BLUE ") + (audienceSide ? "AUDIENCE" : "SCORING");
        for (AprilTagDetection detection : getDetections()) {
            if (detection instanceof AprilTagClusterDetection && detection.ftcPose != null
                    && ((AprilTagClusterDetection) detection).metadata.shortName.equals(name)) {
                return (AprilTagClusterDetection) detection;
            }
        }
        return null;
    }

    /** Camera frames per second; 0 means no pictures are arriving. */
    public float getFps() {
        return visionPortal == null ? 0 : visionPortal.getFps();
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
