package org.firstinspires.ftc.teamcode.vision;

/** The hive tilt decision, kept free of robot classes so it can be checked on a computer. */
public final class HiveMath {

    public enum Tilt { NEAR_CELL_UP, NEAR_CELL_DOWN, UNKNOWN }

    private HiveMath() {
    }

    /**
     * Height of a target above the floor. The camera reports "forward" and "up" relative to
     * the way it points, so its tilt has to be removed; the result then stays the same at
     * any distance.
     *
     * @param pitchDegrees how far the camera points above level
     */
    public static double heightAboveFloor(double cameraHeight, double pitchDegrees,
                                          double forward, double up) {
        double pitch = Math.toRadians(pitchDegrees);
        return cameraHeight + forward * Math.sin(pitch) + up * Math.cos(pitch);
    }

    /**
     * The camera tilt that puts a target at its known height, or NaN if no tilt can.
     * Lets the camera measure its own angle from a CELL.
     */
    public static double pitchFromKnownHeight(double cameraHeight, double targetHeight,
                                              double forward, double up) {
        double distance = Math.hypot(forward, up);
        double ratio = (targetHeight - cameraHeight) / distance;
        if (distance == 0 || Math.abs(ratio) > 1) return Double.NaN;
        return Math.toDegrees(Math.asin(ratio) - Math.atan2(up, forward));
    }

    /**
     * @param near      height of the CELL on our side of the HIVE, or NaN if not seen
     * @param far       height of the other CELL, or NaN if not seen
     * @param threshold a CELL above this height is the upward one
     */
    public static Tilt decide(double near, double far, double threshold) {
        boolean seesNear = !Double.isNaN(near);
        boolean seesFar = !Double.isNaN(far);
        if (seesNear && seesFar) return near > far ? Tilt.NEAR_CELL_UP : Tilt.NEAR_CELL_DOWN;
        if (seesNear) return near > threshold ? Tilt.NEAR_CELL_UP : Tilt.NEAR_CELL_DOWN;
        if (seesFar) return far > threshold ? Tilt.NEAR_CELL_DOWN : Tilt.NEAR_CELL_UP;
        return Tilt.UNKNOWN;
    }
}
