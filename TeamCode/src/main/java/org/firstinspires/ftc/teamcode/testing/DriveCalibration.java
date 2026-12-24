package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.opmodes.auto.AutoDrive;

/**
 * Measures the numbers autonomous needs. Give the robot clear space first.
 *
 *   A : drive forward for 1 second. Measure the inches   -> INCHES_PER_SECOND,
 *       and divide the ticks shown by those inches       -> TICKS_PER_INCH.
 *   B : turn right for 1 second. Measure the degrees     -> DEGREES_PER_SECOND.
 *   Gyro check: turning the robot LEFT by hand must make "Heading" go UP by the same
 *   angle. If it does not, fix HUB_LOGO / HUB_USB in AutoDrive.
 */
@TeleOp(name = "Drive Calibration", group = "Test")
public class DriveCalibration extends LinearOpMode {

    @Override
    public void runOpMode() {
        RobotHardware robot = new RobotHardware(this);
        AutoDrive drive = new AutoDrive(this, robot);
        robot.init();
        drive.init();

        waitForStart();
        drive.resetHeading();

        int leftStart = drive.leftTicks();
        int rightStart = drive.rightTicks();
        while (opModeIsActive()) {
            boolean forward = gamepad1.aWasPressed();
            boolean spin = gamepad1.bWasPressed();
            if (forward || spin) {
                leftStart = drive.leftTicks();
                rightStart = drive.rightTicks();
                ElapsedTime timer = new ElapsedTime();
                while (opModeIsActive() && timer.seconds() < 1.0) {
                    if (forward) {
                        robot.arcadeDrive(AutoDrive.CALIBRATION_POWER, 0);
                    } else {
                        robot.pointTurn(AutoDrive.CALIBRATION_POWER);
                    }
                    sleep(10);
                }
                robot.pointTurn(0);
            }

            telemetry.addLine("A = drive 1 s, B = turn right 1 s");
            telemetry.addData("Heading", drive.hasGyro() ? "%.1f deg" : "NO GYRO", drive.heading());
            telemetry.addData("Ticks since last button", "left %d  right %d",
                    drive.leftTicks() - leftStart, drive.rightTicks() - rightStart);
            telemetry.update();
        }
        robot.stop();
    }
}
