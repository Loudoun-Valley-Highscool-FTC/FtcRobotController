package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.vision.RobotVision;

import java.util.ArrayList;
import java.util.List;

/**
 * Run before every match: battery, every configured part, and the camera.
 *
 *   A (wheels OFF the ground): runs each motor for a moment and checks its encoder counts.
 *   The intake and feeder also run, so watch that they move.
 */
@TeleOp(name = "Pre-Match Check", group = "Test")
public class PreMatchCheck extends LinearOpMode {

    private static final double LOW_BATTERY_VOLTS = 12.5;
    private static final double TEST_POWER = 0.3;
    private static final long TEST_MS = 800;

    private final List<String> missing = new ArrayList<>();
    private final List<String> motorResults = new ArrayList<>();

    @Override
    public void runOpMode() {
        DcMotorEx backLeft = find(DcMotorEx.class, RobotHardware.BACK_LEFT_NAME);
        DcMotorEx backRight = find(DcMotorEx.class, RobotHardware.BACK_RIGHT_NAME);
        DcMotorEx launcher = find(DcMotorEx.class, RobotHardware.LAUNCHER_NAME);
        DcMotorEx intake = find(DcMotorEx.class, RobotHardware.INTAKE_NAME);
        CRServo guider = find(CRServo.class, RobotHardware.GUIDER_NAME);
        find(Servo.class, RobotHardware.LEFT_SERVO_NAME);
        find(Servo.class, RobotHardware.RIGHT_SERVO_NAME);
        find(IMU.class, "imu");

        // Same directions as RobotHardware, so nothing feeds backwards.
        if (intake != null) intake.setDirection(DcMotorSimple.Direction.REVERSE);
        if (guider != null) guider.setDirection(DcMotorSimple.Direction.REVERSE);

        RobotVision vision = new RobotVision(this);
        boolean visionReady = true;
        try {
            vision.init();
        } catch (Exception e) {
            visionReady = false;
        }

        while (opModeInInit() || opModeIsActive()) {
            double volts = 0;
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                volts = Math.max(volts, sensor.getVoltage());
            }

            // Motors only run after START, and only when asked.
            if (opModeIsActive() && gamepad1.aWasPressed()) {
                motorResults.clear();
                testMotor("Left drive", backLeft);
                testMotor("Right drive", backRight);
                testMotor("Launcher", launcher);
                if (intake != null) {
                    intake.setPower(TEST_POWER);
                    sleep(TEST_MS);
                    intake.setPower(0);
                }
                if (guider != null) {
                    guider.setPower(RobotHardware.GUIDER_FEED);
                    sleep(TEST_MS);
                    guider.setPower(RobotHardware.GUIDER_REST);
                }
            }

            telemetry.addData("Battery", "%.1f V%s", volts,
                    volts < LOW_BATTERY_VOLTS ? "  CHANGE IT" : "");
            telemetry.addData("Missing parts", missing.isEmpty() ? "none" : missing.toString());
            telemetry.addData("Camera", !visionReady ? "NOT FOUND"
                    : vision.getFps() > 0 ? "OK, " + vision.getDetections().size() + " seen"
                    : "no pictures yet");
            telemetry.addLine("Press START, lift the wheels, then A to test motors");
            for (String result : motorResults) telemetry.addLine(result);
            telemetry.update();
            sleep(50);
        }
        if (visionReady) vision.close();
    }

    private <T> T find(Class<? extends T> type, String name) {
        T device = hardwareMap.tryGet(type, name);
        if (device == null) missing.add(name);
        return device;
    }

    private void testMotor(String label, DcMotorEx motor) {
        if (motor == null || !opModeIsActive()) return;
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        int start = motor.getCurrentPosition();
        motor.setPower(TEST_POWER);
        sleep(TEST_MS);
        motor.setPower(0);
        int moved = Math.abs(motor.getCurrentPosition() - start);
        motorResults.add(label + ": " + (moved > 20 ? "OK" : "NO ENCODER COUNTS, check cables")
                + " (" + moved + ")");
    }
}
