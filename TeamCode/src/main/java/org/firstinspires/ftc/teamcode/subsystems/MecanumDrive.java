package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class MecanumDrive {
    private DcMotor frontLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor backLeftMotor;
    private DcMotor backRightMotor;

    private double frontLeftPower = 0.0;
    private double frontRightPower = 0.0;
    private double backLeftPower = 0.0;
    private double backRightPower = 0.0;

    public void init(HardwareMap hardwareMap) {
        frontLeftMotor = hardwareMap.dcMotor.get("front_left_motor");
        frontRightMotor = hardwareMap.dcMotor.get("front_right_motor");
        backLeftMotor = hardwareMap.dcMotor.get("back_left_motor");
        backRightMotor = hardwareMap.dcMotor.get("back_right_motor");

        for (DcMotor motor : new DcMotor[]{frontLeftMotor, frontRightMotor, backLeftMotor, backRightMotor}) {
            motor.setDirection(DcMotor.Direction.FORWARD);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    private static double sign(boolean reversed) {
        return reversed ? -1.0 : 1.0;
    }

    public void setWheelPowers(double frontLeft, double frontRight, double backLeft, double backRight) {
        double max = 1.0;
        max = Math.max(max, Math.abs(frontLeft));
        max = Math.max(max, Math.abs(frontRight));
        max = Math.max(max, Math.abs(backLeft));
        max = Math.max(max, Math.abs(backRight));

        frontLeftPower = frontLeft / max;
        frontRightPower = frontRight / max;
        backLeftPower = backLeft / max;
        backRightPower = backRight / max;

        frontLeftMotor.setPower(frontLeftPower * sign(DriveConfig.FRONT_LEFT_REVERSED));
        frontRightMotor.setPower(frontRightPower * sign(DriveConfig.FRONT_RIGHT_REVERSED));
        backLeftMotor.setPower(backLeftPower * sign(DriveConfig.BACK_LEFT_REVERSED));
        backRightMotor.setPower(backRightPower * sign(DriveConfig.BACK_RIGHT_REVERSED));
    }

    public void drive(double forward, double right, double rotate) {
        if (DriveConfig.STRAFE_REVERSED) right = -right;
        if (DriveConfig.TURN_REVERSED) rotate = -rotate;
        double angle = Math.toRadians(DriveConfig.INPUT_ROTATION_DEG);
        double left = -right;
        double rotatedForward = forward * Math.cos(angle) - left * Math.sin(angle);
        double rotatedLeft = forward * Math.sin(angle) + left * Math.cos(angle);
        double rotatedRight = -rotatedLeft;

        setWheelPowers(
                rotatedForward + rotatedRight + rotate,
                rotatedForward - rotatedRight - rotate,
                rotatedForward - rotatedRight + rotate,
                rotatedForward + rotatedRight - rotate);
    }

    public void driveRelativeTo(double forward, double right, double rotate, double turnedRadians) {
        double left = -right;
        double robotForward = forward * Math.cos(turnedRadians) + left * Math.sin(turnedRadians);
        double robotLeft = -forward * Math.sin(turnedRadians) + left * Math.cos(turnedRadians);
        drive(robotForward, -robotLeft, rotate);
    }

    public void stop() {
        setWheelPowers(0.0, 0.0, 0.0, 0.0);
    }

    public double getFrontLeftPower() {
        return frontLeftPower;
    }

    public double getFrontRightPower() {
        return frontRightPower;
    }

    public double getBackLeftPower() {
        return backLeftPower;
    }

    public double getBackRightPower() {
        return backRightPower;
    }
}
