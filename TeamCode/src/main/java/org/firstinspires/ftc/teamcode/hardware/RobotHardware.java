package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.vision.VisionManager;

public class RobotHardware {
    public static final String BACK_LEFT_NAME   = "backLeft";
    public static final String BACK_RIGHT_NAME  = "backRight";
    public static final String INTAKE_NAME      = "intake";
    public static final String LAUNCHER_NAME    = "launcher";
    public static final String LEFT_SERVO_NAME  = "frontLeft";
    public static final String RIGHT_SERVO_NAME = "frontRight";
    public static final String GUIDER_NAME      = "guider";
    public static final String IMU_NAME         = "imu";

    public static final double DRIVE_SPEED     = 0.8;
    public static final double INTAKE_POWER    = 1.0;
    public static final double LAUNCHER_POWER  = 1.0;  //1.0;
    public static final double LAUNCHER_POWER_STEP = 0.05;
    public static final double LAUNCHER_POWER_MIN  = 0.0;
    public static final double LAUNCHER_POWER_MAX  = 1.0;
    public static final double SERVO_OPEN      = 1.0;
    public static final double SERVO_CLOSED    = 0.0;
    public static final double GUIDER_FEED     = 1.0;
    public static final double GUIDER_REST     = 0.0;

    private static final double ACCEL_RATE = 2.5;
    private static final double DECEL_RATE = 5.0;
    private static final double REVERSAL_DELAY = 0.15;

    private DcMotor backLeft;
    private DcMotor backRight;
    private DcMotor intake;
    private DcMotor launcher;
    private Servo leftServo;
    private Servo rightServo;
    private Servo guiderPositional;
    private CRServo guiderContinuous;
    private IMU imu;
    private VisionManager visionManager;

    private double launcherPower = LAUNCHER_POWER;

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

        try { backLeft  = hardwareMap.get(DcMotor.class, BACK_LEFT_NAME); } catch (Exception ignored) {}
        try { backRight = hardwareMap.get(DcMotor.class, BACK_RIGHT_NAME); } catch (Exception ignored) {}
        try { intake    = hardwareMap.get(DcMotor.class, INTAKE_NAME); } catch (Exception ignored) {}
        try { launcher  = hardwareMap.get(DcMotor.class, LAUNCHER_NAME); } catch (Exception ignored) {}
        try { leftServo  = hardwareMap.get(Servo.class, LEFT_SERVO_NAME); } catch (Exception ignored) {}
        try { rightServo = hardwareMap.get(Servo.class, RIGHT_SERVO_NAME); } catch (Exception ignored) {}

        try {
            guiderPositional = hardwareMap.get(Servo.class, GUIDER_NAME);
        } catch (Exception e1) {
            try {
                guiderContinuous = hardwareMap.get(CRServo.class, GUIDER_NAME);
            } catch (Exception ignored) {}
        }

        try {
            imu = hardwareMap.get(IMU.class, IMU_NAME);
            IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
            );
            imu.initialize(parameters);
        } catch (Exception e) {
            // soft fallback if imu is not configured in current hardwaremap
            imu = null;
        }

        try {
            visionManager = new VisionManager();
            visionManager.init(hardwareMap);
        } catch (Exception e) {
            visionManager = null;
        }

        if (backLeft != null) backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        if (backRight != null) backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        if (intake != null) intake.setDirection(DcMotorSimple.Direction.REVERSE);

        if (backLeft != null) backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (backRight != null) backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        //speed test maybe work
        try {
            if (backLeft != null) backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            if (backRight != null) backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        } catch (Exception ignored) {}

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

        if (backLeft != null) backLeft.setPower(currentLeftPower);
        if (backRight != null) backRight.setPower(currentRightPower);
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

    public void setIntakePower(double power) {
        if (intake != null) intake.setPower(power);
    }

    public double getIntakePower() {
        return intake != null ? intake.getPower() : 0.0;
    }

    public void setLauncherPower(double power) {
        if (launcher != null) launcher.setPower(power);
    }

    public double getLauncherPower() {
        return launcher != null ? launcher.getPower() : 0.0;
    }

    public void openServos() {
        setServoPositions(SERVO_OPEN);
    }

    public void closeServos() {
        setServoPositions(SERVO_CLOSED);
    }

    public void setServoPositions(double position) {
        if (leftServo != null) leftServo.setPosition(position);
        if (rightServo != null) rightServo.setPosition(position);
    }

    public void guideAndShoot(boolean on) {
        if (launcher != null) launcher.setPower(on ? launcherPower : 0);
        feed(on);
    }

    // pre-calibrates launcher motor power state so shooting is identical every time
    public void calcShoot(double targetPower) {
        this.launcherPower = Math.max(LAUNCHER_POWER_MIN, Math.min(LAUNCHER_POWER_MAX, targetPower));
    }

    // pre-calibrated shoot command: revs flywheel at pre-calibrated power state
    public void shoot(boolean on) {
        if (launcher != null) {
            launcher.setPower(on ? launcherPower : 0.0);
        }
    }

    // uppercase alias for backward compatibility across teleop opmodes
    public void Shoot(boolean on) {
        shoot(on);
    }

    // closed-loop pidf velocity control for constant flywheel rpm
    public static final double MAX_FLYWHEEL_RPM = 6000.0;

    public void setLauncherRPM(double targetRPM) {
        if (launcher instanceof DcMotorEx) {
            double ticksPerSec = (targetRPM / 60.0) * TICKS_PER_REV;
            ((DcMotorEx) launcher).setVelocity(ticksPerSec);
        } else if (launcher != null) {
            launcher.setPower(Math.max(0.0, Math.min(1.0, targetRPM / MAX_FLYWHEEL_RPM)));
        }
    }

    // closed-loop proportional drivetrain heading auto-alignment toward target goal
    public boolean autoAlignToHeading(double targetHeadingDegrees, double toleranceDegrees) {
        double currentHeading = getHeadingDegrees();
        double headingError = org.firstinspires.ftc.teamcode.path.Position2D.fromDegrees(0, 0, targetHeadingDegrees - currentHeading).getHeadingDegrees();

        if (Math.abs(headingError) <= toleranceDegrees) {
            arcadeDrive(0, 0);
            return true; // drivetrain aligned with target heading
        }

        double kP = 0.02; // heading alignment proportional gain
        double turnPower = Math.max(-0.6, Math.min(0.6, headingError * kP));
        arcadeDrive(0, turnPower);
        return false; // alignment in progress
    }

    // 2d kinematic projectile trajectory model:
    // 1. horizontal motion: x(t) = v0 * cos(theta) * t  =>  t = d / (v0 * cos(theta))
    // 2. vertical motion:   y(t) = y0 + v0 * sin(theta) * t - (1/2) * g * t^2
    // 3. solving for exit velocity v0: v0 = sqrt( (g * d^2) / (2 * cos^2(theta) * (d * tan(theta) - dh)) )

    // update this angle value once physical launcher exit angle is measured on the real robot
    public static final double LAUNCHER_ANGLE_DEG = 45.0; // fixed launcher exit ramp angle (degrees)
    public static final double GRAVITY_FT_PER_SEC2 = 32.174; // standard gravitational acceleration (ft/s^2)
    public static final double TARGET_HEIGHT_DELTA_FT = 1.5; // vertical offset to target goal center (ft)
    public static final double MAX_EXIT_VELOCITY_FT_PER_SEC = 25.0; // maximum ball exit velocity at 100% power (ft/s)

    /**
     * calculates required exit velocity using parabolic arc kinematics
     * and regulates flywheel speed based on target distance.
     */
    public void shootFromDistance(double distanceFeet) {
        if (distanceFeet <= 0.1) {
            shoot(false);
            return;
        }

        // update this angle value once physical launcher exit angle is measured on the real robot
        double thetaRad = Math.toRadians(LAUNCHER_ANGLE_DEG);
        double cosTheta = Math.cos(thetaRad);
        double tanTheta = Math.tan(thetaRad);

        // parabolic trajectory formula: v0 = sqrt( (g * d^2) / (2 * cos^2(theta) * (d * tan(theta) - dh)) )
        double denominator = 2.0 * cosTheta * cosTheta * (distanceFeet * tanTheta - TARGET_HEIGHT_DELTA_FT);
        
        if (denominator <= 0) {
            setLauncherPower(LAUNCHER_POWER_MAX); // fallback to max power if out of parabolic trajectory range
            return;
        }

        double requiredVelocity = Math.sqrt((GRAVITY_FT_PER_SEC2 * distanceFeet * distanceFeet) / denominator);
        double calculatedPower = Math.max(LAUNCHER_POWER_MIN, 
                Math.min(LAUNCHER_POWER_MAX, requiredVelocity / MAX_EXIT_VELOCITY_FT_PER_SEC));

        this.launcherPower = calculatedPower;
        setLauncherPower(calculatedPower);
    }

    /**
     * autonomous shooting pipeline combining target alignment, computer vision distance estimation,
     * and trajectory kinematic power calculation.
     */
    public void autoShootWithVision() {
        double targetHeading = 0.0; // heading facing target goal
        if (autoAlignToHeading(targetHeading, 2.0)) {
            double detectedDistance = detectTargetDistanceCV();
            shootFromDistance(detectedDistance);
            feed(true);
        }
    }

    /**
     * computer vision pipeline estimator: returns distance in feet to detected target goal/apriltag.
     */
    public double detectTargetDistanceCV() {
        if (visionManager != null && visionManager.hasTarget()) {
            return visionManager.getAprilTagDistanceFeet();
        }
        return 5.0; // estimated target distance fallback in feet
    }

    public void changeLauncherPower(double delta) {
        launcherPower = Math.max(LAUNCHER_POWER_MIN,
                Math.min(LAUNCHER_POWER_MAX, launcherPower + delta));
    }

    public double getLauncherSetPower() {
        return launcherPower;
    }

    public void feed(boolean on) {
        if (guiderContinuous != null) {
            guiderContinuous.setPower(on ? 1.0 : 0.0);
        } else if (guiderPositional != null) {
            guiderPositional.setPosition(on ? GUIDER_FEED : GUIDER_REST);
        }
    }

    public void setGuiderPosition(double position) {
        if (guiderContinuous != null) {
            guiderContinuous.setPower(position);
        } else if (guiderPositional != null) {
            guiderPositional.setPosition(position);
        }
    }

    public double getGuiderPosition() {
        if (guiderContinuous != null) {
            return guiderContinuous.getPower();
        } else if (guiderPositional != null) {
            return guiderPositional.getPosition();
        }
        return 0.0;
    }

    public void stop() {
        currentLeftPower = 0;
        currentRightPower = 0;
        leftReverseUntil = 0;
        rightReverseUntil = 0;
        lastDriveTime = System.nanoTime();

        if (backLeft != null) backLeft.setPower(0);
        if (backRight != null) backRight.setPower(0);
        if (intake != null) intake.setPower(0);
        if (launcher != null) launcher.setPower(0);
        if (guiderContinuous != null) guiderContinuous.setPower(0);
        if (guiderPositional != null) guiderPositional.setPosition(GUIDER_REST);
    }

    public double getHeadingDegrees() {
        if (imu != null) {
            return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        }
        return 0.0;
    }

    public void resetHeading() {
        if (imu != null) {
            imu.resetYaw();
        }
    }

    //speed test maybe work
    public static final double TICKS_PER_REV = 537.7;
    public static final double WHEEL_DIAMETER_FEET = 0.246;

    //speed test maybe work
    public double getEncoderSpeed() {
        try {
            if (backLeft instanceof DcMotorEx && backRight instanceof DcMotorEx) {
                double leftVel = Math.abs(((DcMotorEx) backLeft).getVelocity());
                double rightVel = Math.abs(((DcMotorEx) backRight).getVelocity());
                double avgVel = (leftVel + rightVel) / 2.0;
                return (avgVel / TICKS_PER_REV) * (Math.PI * WHEEL_DIAMETER_FEET);
            }
        } catch (Exception ignored) {}
        return 0.0;
    }
}
