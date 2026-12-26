package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class RobotHardware {
    public static final String BACK_LEFT_NAME   = "backLeft";
    public static final String BACK_RIGHT_NAME  = "backRight";
    public static final String INTAKE_NAME      = "intake";
    public static final String LAUNCHER_NAME    = "launcher";
    public static final String LEFT_SERVO_NAME  = "frontLeft";
    public static final String RIGHT_SERVO_NAME = "frontRight";
    public static final String GUIDER_NAME      = "guider";
    public static final String WEBCAM_NAME      = "Webcam 1";

    public static final double DRIVE_SPEED     = 0.8;
    public static final double INTAKE_POWER    = 1.0;
    // Launcher uses encoder velocity control (ticks/sec) for consistent shots. Tune on field.
    public static final double LAUNCHER_VELOCITY      = 1600;  // target ticks/sec
    public static final double LAUNCHER_VELOCITY_STEP = 25;    // per dpad press
    public static final double LAUNCHER_VELOCITY_MIN  = 0;
    public static final double LAUNCHER_VELOCITY_MAX  = 2800;  // GoBILDA 5202/3/4 free speed (28 CPR @ 6000 RPM)
    public static final double LAUNCHER_AT_SPEED_TOL  = 50;    // "at speed" window
    // The speed must stay in the window this long, so a wheel swinging past it does not count.
    public static final double LAUNCHER_STEADY_SECONDS = 0.15;
    // Set from the "Launcher PIDF Tuner" op mode, then turn USE_CUSTOM_PIDF on.
    public static final boolean USE_CUSTOM_PIDF = false;
    public static final double LAUNCHER_P = 10;
    public static final double LAUNCHER_I = 3;
    public static final double LAUNCHER_D = 0;
    public static final double LAUNCHER_F = 0;
    public static final double SERVO_OPEN      = 1.0;
    public static final double SERVO_CLOSED    = 0.0;
    // Guider is a continuous-rotation servo: these are powers, not positions (REST = stop).
    public static final double GUIDER_FEED     = 1.0;
    public static final double GUIDER_REST     = 0.0;

    private static final double ACCEL_RATE = 2.5;
    private static final double DECEL_RATE = 5.0;
    private static final double REVERSAL_DELAY = 0.08; // was 0.15; raise it if reversing jerks

    private DcMotor backLeft;
    private DcMotor backRight;
    private DcMotor intake;
    private DcMotorEx launcher;
    private Servo leftServo;
    private Servo rightServo;
    private CRServo guider;

    private double launcherVelocity = LAUNCHER_VELOCITY;
    private long inWindowSince = 0; // 0 = the launcher is not at speed

    private double currentLeftPower = 0.0;
    private double currentRightPower = 0.0;
    private double leftReverseUntil = 0.0;
    private double rightReverseUntil = 0.0;
    private long lastDriveTime = System.nanoTime();

    private final LinearOpMode opMode;

    public RobotHardware(LinearOpMode opMode) {
        this.opMode = opMode;
    }

    public void init() {
        HardwareMap hardwareMap = opMode.hardwareMap;

        backLeft  = hardwareMap.get(DcMotor.class, BACK_LEFT_NAME);
        backRight = hardwareMap.get(DcMotor.class, BACK_RIGHT_NAME);
        intake    = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        launcher  = hardwareMap.get(DcMotorEx.class, LAUNCHER_NAME);
        leftServo  = hardwareMap.get(Servo.class, LEFT_SERVO_NAME);
        rightServo = hardwareMap.get(Servo.class, RIGHT_SERVO_NAME);
        guider     = hardwareMap.get(CRServo.class, GUIDER_NAME);

        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        guider.setDirection(DcMotorSimple.Direction.REVERSE);

        // Velocity control needs the encoder wired to the launcher's port.
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        if (USE_CUSTOM_PIDF) {
            launcher.setVelocityPIDFCoefficients(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F);
        }

        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        stop();
    }

    public void arcadeDrive(double drive, double turn) {
        double leftPower  = drive + turn;
        double rightPower = drive - turn;

        double max = Math.max(Math.abs(leftPower), Math.abs(rightPower));
        if (max > 1.0) {
            leftPower  /= max;
            rightPower /= max;
        }

        double targetLeft = leftPower * DRIVE_SPEED;
        double targetRight = rightPower * DRIVE_SPEED;

        long now = System.nanoTime();
        double dt = Math.max(0.0, Math.min((now - lastDriveTime) / 1e9, 0.05));
        lastDriveTime = now;
        double time = now / 1e9;

        if (leftReverseUntil == 0 && currentLeftPower * targetLeft < 0) {
        leftReverseUntil = -1;
        }

        if (currentRightPower * targetRight < 0) {
            rightReverseUntil = -1;
        }

        if (leftReverseUntil != 0) {
            if (Math.abs(currentLeftPower) > 0.001) {
                targetLeft = 0;
            } else {
                currentLeftPower = 0;
                if (leftReverseUntil < 0) {
                    leftReverseUntil = time + REVERSAL_DELAY;
                }
                if (time < leftReverseUntil) {
                    targetLeft = 0;
                } else {
                    leftReverseUntil = 0;
                }
            }
        }

        if (rightReverseUntil != 0) {
            if (Math.abs(currentRightPower) > 0.001) {
                targetRight = 0;
            } else {
                currentRightPower = 0;
                if (rightReverseUntil < 0) {
                    rightReverseUntil = time + REVERSAL_DELAY;
                }
                if (time < rightReverseUntil) {
                    targetRight = 0;
                } else {
                    rightReverseUntil = 0;
                }
            }
        }

        currentLeftPower = rampPower(currentLeftPower, targetLeft, dt);
        currentRightPower = rampPower(currentRightPower, targetRight, dt);

        backLeft.setPower(currentLeftPower);
        backRight.setPower(currentRightPower);
    }
    private double rampPower(double current, double target, double dt) {
        double rate = Math.abs(target) > Math.abs(current)
                ? ACCEL_RATE : DECEL_RATE;
        double maxChange = rate * dt;
        double difference = target - current;

        if (Math.abs(difference) <= maxChange) {
            return target;
        }

        return current + Math.copySign(maxChange, difference);
    }

    public void driveStraight(double power) {
        arcadeDrive(power, 0);
    }

    /**
     * Pivot in place with no acceleration ramp or reversal delay, so switching
     * turn direction is instant (no cooldown). power > 0 turns right, < 0 left.
     * Keeps the ramp state in sync so returning to arcadeDrive is still smooth.
     */
    public void pointTurn(double power) {
        currentLeftPower  = power;
        currentRightPower = -power;
        leftReverseUntil  = 0;
        rightReverseUntil = 0;
        lastDriveTime = System.nanoTime();

        backLeft.setPower(power);
        backRight.setPower(-power);
    }

    public void setIntakePower(double power) {
        intake.setPower(power);
    }

    public double getIntakePower() {
        return intake.getPower();
    }

    public void setLauncherVelocity(double ticksPerSecond) {
        launcher.setVelocity(ticksPerSecond);
    }

    /** Actual measured flywheel velocity (ticks/sec) from the encoder. */
    public double getLauncherVelocity() {
        return launcher.getVelocity();
    }

    public void openServos() {
        setServoPositions(SERVO_OPEN);
    }

    public void closeServos() {
        setServoPositions(SERVO_CLOSED);
    }

    public void setServoPositions(double position) {
        leftServo.setPosition(position);
        rightServo.setPosition(position);
    }
    
    public void guideAndShoot(boolean on) {
        launcher.setVelocity(on ? launcherVelocity : 0);
        guider.setPower(on ? GUIDER_FEED : GUIDER_REST);
    }
    public void Shoot(boolean on) {
        launcher.setVelocity(on ? launcherVelocity : 0);
    }

    /** True once the flywheel has stayed within tolerance of its target for a moment. */
    public boolean launcherAtSpeed() {
        if (Math.abs(launcher.getVelocity() - launcherVelocity) >= LAUNCHER_AT_SPEED_TOL) {
            inWindowSince = 0;
            return false;
        }
        if (inWindowSince == 0) inWindowSince = System.nanoTime();
        return (System.nanoTime() - inWindowSince) / 1e9 >= LAUNCHER_STEADY_SECONDS;
    }

    /** Makes the steady-speed wait start again, for example before the next shot. */
    public void restartSteadyCheck() {
        inWindowSince = 0;
    }

    public void changeLauncherVelocity(double delta) {
        setLauncherTargetVelocity(launcherVelocity + delta);
    }

    /** Sets the speed that Shoot(true) spins up to. */
    public void setLauncherTargetVelocity(double ticksPerSecond) {
        launcherVelocity = Math.max(LAUNCHER_VELOCITY_MIN,
                Math.min(LAUNCHER_VELOCITY_MAX, ticksPerSecond));
    }

    public double getLauncherSetVelocity() {
        return launcherVelocity;
    }

    public void feed(boolean on) {
        guider.setPower(on ? GUIDER_FEED : GUIDER_REST);
    }


    public void setGuiderPower(double power) {
        guider.setPower(power);
    }

    public double getGuiderPower() {
        return guider.getPower();
    }

    public void stop() {
        currentLeftPower = 0;
        currentRightPower = 0;
        leftReverseUntil = 0;
        rightReverseUntil = 0;
        lastDriveTime = System.nanoTime();

        backLeft.setPower(0);
        backRight.setPower(0);
        intake.setPower(0);
        launcher.setVelocity(0);
        guider.setPower(GUIDER_REST);
    }
}
