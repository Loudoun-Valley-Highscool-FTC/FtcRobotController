package org.firstinspires.ftc.teamcode.hardware;

/** Launcher speed for a given camera distance to the HIVE CELL. */
public final class ShotTable {

    /** Turn on after filling in the table. Off keeps the driver's D-pad speed trim. */
    public static final boolean ENABLED = false;

    // { camera range in inches, launcher ticks per second }, nearest first.
    // TUNE: at each distance, find the speed that scores and write it here. While every
    // speed is the same, distance changes nothing.
    private static final double[][] TABLE = {
            {24, RobotHardware.LAUNCHER_VELOCITY},
            {48, RobotHardware.LAUNCHER_VELOCITY},
            {72, RobotHardware.LAUNCHER_VELOCITY},
    };

    private ShotTable() {
    }

    public static double velocityFor(double range) {
        if (range <= TABLE[0][0]) return TABLE[0][1];
        for (int i = 1; i < TABLE.length; i++) {
            if (range <= TABLE[i][0]) {
                double part = (range - TABLE[i - 1][0]) / (TABLE[i][0] - TABLE[i - 1][0]);
                return TABLE[i - 1][1] + part * (TABLE[i][1] - TABLE[i - 1][1]);
            }
        }
        return TABLE[TABLE.length - 1][1];
    }
}
