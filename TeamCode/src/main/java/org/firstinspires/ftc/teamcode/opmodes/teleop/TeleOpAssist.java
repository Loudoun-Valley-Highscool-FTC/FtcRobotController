package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/**
 * Driver help shared by all the TeleOps:
 *   - the feeder only runs when the launcher is at speed (hold D-pad right to override)
 *   - two short rumbles when the launcher reaches speed
 *   - three rumbles with 1:00 left (FLOWER scoring opens)
 *   - one long rumble with 0:20 left (go PARK)
 */
public class TeleOpAssist {

    private static final double FLOWERS_OPEN_AT = 60;  // seconds into TeleOp
    private static final double GO_PARK_AT      = 100;

    private final LinearOpMode opMode;
    private final RobotHardware robot;
    private final ElapsedTime clock = new ElapsedTime();
    private boolean wasReady = false;
    private boolean flowersWarned = false;
    private boolean parkWarned = false;
    private boolean wasFeeding = false;
    private String shotSpeeds = "";
    private final CycleTimer cycleTimer = new CycleTimer();

    public TeleOpAssist(LinearOpMode opMode, RobotHardware robot) {
        this.opMode = opMode;
        this.robot = robot;
    }

    /** Call right after waitForStart(). */
    public void start() {
        clock.reset();
    }

    /** Call once per loop. Returns true if the feeder should run. */
    public boolean update(boolean launcherOn, boolean feedButton) {
        boolean ready = launcherOn && robot.launcherAtSpeed();
        if (ready && !wasReady) {
            opMode.gamepad1.rumbleBlips(2);
        }
        wasReady = ready;

        if (!flowersWarned && clock.seconds() >= FLOWERS_OPEN_AT) {
            flowersWarned = true;
            opMode.gamepad1.rumbleBlips(3);
        }
        if (!parkWarned && clock.seconds() >= GO_PARK_AT) {
            parkWarned = true;
            opMode.gamepad1.rumble(1500);
        }

        boolean override = opMode.gamepad1.dpad_right;
        boolean feed = feedButton && (ready || override);
        // Speeds of the latest shots, to match a shot that flies over with its speed.
        if (feed && !wasFeeding) {
            shotSpeeds = String.format("%.0f ", robot.getLauncherVelocity()) + shotSpeeds;
            if (shotSpeeds.length() > 30) shotSpeeds = shotSpeeds.substring(0, 30);
        }
        wasFeeding = feed;
        cycleTimer.update(feed, clock.seconds());
        opMode.telemetry.addData("Cycle", "last %.1f s, average %.1f s, %d done",
                cycleTimer.last(), cycleTimer.average(), cycleTimer.cycles());
        opMode.telemetry.addData("Shot speeds, newest first", shotSpeeds);
        opMode.telemetry.addData("Feed lock",
                override ? "OVERRIDDEN" : ready ? "ready" : "waiting for launcher speed");
        return feed;
    }
}
