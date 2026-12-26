package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/**
 * Drives in inches and turns in degrees. Works on time alone; the gyro and the drive
 * encoders make it more accurate once they are checked with "Drive Calibration".
 */
public class AutoDrive {

    // ---------------- Measure these with the Drive Calibration op mode ----------------
    public static final double INCHES_PER_SECOND  = 24;   // driving at CALIBRATION_POWER
    public static final double DEGREES_PER_SECOND = 180;  // turning at CALIBRATION_POWER
    public static final double TICKS_PER_INCH     = 45;   // goBILDA 19.2:1 motor, 96 mm wheel
    // Which way the Control Hub is mounted (needed for the gyro).
    private static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    private static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    public static final double CALIBRATION_POWER = 0.4;

    private static final double HEADING_KP = 0.01;         // steering while driving
    private static final double HEADING_MAX_CORRECTION = 0.1;
    private static final double TURN_KP = 0.012;
    private static final double TURN_MIN_POWER = 0.15;
    private static final double TURN_TOLERANCE = 2;        // degrees
    private static final double SETTLE_SECONDS = 0.15;

    public boolean useGyro = false;
    public boolean useEncoders = false;

    private final LinearOpMode opMode;
    private final RobotHardware robot;
    private DcMotor left;
    private DcMotor right;
    private IMU imu;
    private double targetHeading = 0; // degrees, + is left (the gyro's convention)

    public AutoDrive(LinearOpMode opMode, RobotHardware robot) {
        this.opMode = opMode;
        this.robot = robot;
    }

    public void init() {
        left = opMode.hardwareMap.get(DcMotor.class, RobotHardware.BACK_LEFT_NAME);
        right = opMode.hardwareMap.get(DcMotor.class, RobotHardware.BACK_RIGHT_NAME);
        try {
            imu = opMode.hardwareMap.get(IMU.class, "imu");
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
        } catch (Exception e) {
            imu = null; // no gyro: turns are timed
        }
    }

    /** Call at START: the direction the robot faces now becomes heading 0. */
    public void resetHeading() {
        targetHeading = 0;
        if (imu != null) imu.resetYaw();
    }

    public boolean hasGyro() {
        return imu != null;
    }

    public double heading() {
        return imu == null ? 0 : imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    public int leftTicks() {
        return left.getCurrentPosition();
    }

    public int rightTicks() {
        return right.getCurrentPosition();
    }

    public static double driveSeconds(double inches, double power) {
        return Math.abs(inches) / (INCHES_PER_SECOND * power / CALIBRATION_POWER);
    }

    public static double turnSeconds(double degrees, double power) {
        return Math.abs(degrees) / (DEGREES_PER_SECOND * power / CALIBRATION_POWER);
    }

    /** Positive inches is forward. */
    public void drive(double inches, double power) {
        double expected = driveSeconds(inches, power);
        int startLeft = leftTicks();
        int startRight = rightTicks();
        ElapsedTime timer = new ElapsedTime();

        while (opMode.opModeIsActive()) {
            double ticks = (Math.abs(leftTicks() - startLeft)
                    + Math.abs(rightTicks() - startRight)) / 2.0;
            // Ticks that never move mean the encoders are unplugged: fall back to time.
            boolean encodersWork = useEncoders && (timer.seconds() < 0.5 || ticks > 20);
            boolean done = encodersWork
                    ? ticks >= Math.abs(inches) * TICKS_PER_INCH || timer.seconds() > 2 * expected
                    : timer.seconds() >= expected;
            if (done) break;

            double turn = 0;
            if (useGyro && imu != null) {
                turn = clip(-HEADING_KP * headingError(), HEADING_MAX_CORRECTION);
            }
            // arcadeDrive ramps the power up, so it must be called over and over.
            robot.arcadeDrive(Math.copySign(power, inches), turn);
            opMode.sleep(10);
        }
        halt();
    }

    /** Positive degrees is right. */
    public void turn(double degrees, double power) {
        targetHeading -= degrees;
        if (useGyro && imu != null) {
            turnToTarget(power, 2 * turnSeconds(degrees, power) + 0.5);
        } else {
            ElapsedTime timer = new ElapsedTime();
            while (opMode.opModeIsActive() && timer.seconds() < turnSeconds(degrees, power)) {
                robot.pointTurn(Math.copySign(power, degrees));
                opMode.sleep(10);
            }
        }
        halt();
    }

    /** Gyro only: turns back to where the route expects us to be facing. */
    public void correctHeading() {
        turn(0, CALIBRATION_POWER);
    }

    private void turnToTarget(double maxPower, double timeout) {
        ElapsedTime timer = new ElapsedTime();
        while (opMode.opModeIsActive() && timer.seconds() < timeout) {
            double error = headingError();
            if (Math.abs(error) <= TURN_TOLERANCE) return;
            double power = Math.min(maxPower,
                    Math.max(TURN_MIN_POWER, TURN_KP * Math.abs(error)));
            robot.pointTurn(-Math.copySign(power, error));
            opMode.sleep(10);
        }
    }

    private double headingError() {
        return AngleUnit.normalizeDegrees(targetHeading - heading());
    }

    private void halt() {
        robot.pointTurn(0); // stop both wheels and reset the ramp
        ElapsedTime timer = new ElapsedTime();
        while (opMode.opModeIsActive() && timer.seconds() < SETTLE_SECONDS) {
            opMode.sleep(10);
        }
    }

    private static double clip(double value, double limit) {
        return Math.max(-limit, Math.min(limit, value));
    }
}
