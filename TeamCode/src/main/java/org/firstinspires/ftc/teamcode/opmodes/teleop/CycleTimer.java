package org.firstinspires.ftc.teamcode.opmodes.teleop;

/** Times scoring cycles: from the start of one group of shots to the start of the next. */
public class CycleTimer {
    // Feeding that stops for less than this is still the same group of shots.
    private static final double NEW_GROUP_AFTER = 3.0;

    private double groupStart = -1;
    private double lastFed = -1;
    private double lastCycle = 0;
    private double total = 0;
    private int cycles = 0;

    /** Call once per loop with the time in seconds. */
    public void update(boolean feeding, double now) {
        if (!feeding) return;
        if (groupStart < 0) {
            groupStart = now;
        } else if (now - lastFed >= NEW_GROUP_AFTER) {
            lastCycle = now - groupStart;
            total += lastCycle;
            cycles++;
            groupStart = now;
        }
        lastFed = now;
    }

    public int cycles()     { return cycles; }
    public double last()    { return lastCycle; }
    public double average() { return cycles == 0 ? 0 : total / cycles; }
}
