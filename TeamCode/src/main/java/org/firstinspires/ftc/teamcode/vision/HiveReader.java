package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

/** Reads which way our HIVE is tilted from the camera. */
public class HiveReader {

    // ---------------- Measure these for our robot ----------------
    public static final double CAMERA_HEIGHT_INCHES = 12;  // MEASURE: lens above the floor
    public static final double CAMERA_PITCH_DEGREES = 30;  // from "Camera Check"

    // From Competition Manual figure 9-10: the camera reports the centre of the CELL opening,
    // which is about 59.5 in. high when the CELL is up and 36.6 in. when it is down.
    public static final double CELL_UP_CENTER_INCHES   = 59.5;
    public static final double CELL_DOWN_CENTER_INCHES = 36.6;
    public static final double CELL_UP_HEIGHT_INCHES =
            (CELL_UP_CENTER_INCHES + CELL_DOWN_CENTER_INCHES) / 2;

    private static final int AGREEING_READS = 5; // one bad frame must not decide
    private static final long READ_GAP_MS = 40;

    private final LinearOpMode opMode;
    private final RobotVision vision;

    public HiveReader(LinearOpMode opMode, RobotVision vision) {
        this.opMode = opMode;
        this.vision = vision;
    }

    /** Height of a CELL above the floor in inches, or NaN if it is not in view. */
    public double cellHeight(boolean redAlliance, boolean audienceSide) {
        AprilTagClusterDetection cell = vision.getCell(redAlliance, audienceSide);
        if (cell == null) return Double.NaN;
        return HiveMath.heightAboveFloor(CAMERA_HEIGHT_INCHES, CAMERA_PITCH_DEGREES,
                cell.ftcPose.y, cell.ftcPose.z);
    }

    /** One quick look, for telemetry. */
    public HiveMath.Tilt look(boolean redAlliance, boolean onAudienceSide) {
        return HiveMath.decide(cellHeight(redAlliance, onAudienceSide),
                cellHeight(redAlliance, !onAudienceSide), CELL_UP_HEIGHT_INCHES);
    }

    /** Waits for several reads in a row to agree. UNKNOWN if they never do. */
    public HiveMath.Tilt read(boolean redAlliance, boolean onAudienceSide, double timeoutSeconds) {
        ElapsedTime timer = new ElapsedTime();
        HiveMath.Tilt last = HiveMath.Tilt.UNKNOWN;
        int agreeing = 0;
        while (opMode.opModeIsActive() && timer.seconds() < timeoutSeconds) {
            HiveMath.Tilt now = look(redAlliance, onAudienceSide);
            agreeing = now == last ? agreeing + 1 : 1;
            last = now;
            if (now != HiveMath.Tilt.UNKNOWN && agreeing >= AGREEING_READS) return now;
            opMode.sleep(READ_GAP_MS);
        }
        return HiveMath.Tilt.UNKNOWN;
    }
}
