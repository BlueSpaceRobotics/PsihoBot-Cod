package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.DriveConfig;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;

@TeleOp(name = "Motor_Test")
public class MotorTestTeleOp extends OpMode {
    private final MecanumDrive drive = new MecanumDrive();

    @Override
    public void init() {
        drive.init(hardwareMap);
    }

    @Override
    public void loop() {
        double p = DriveConfig.MOTOR_TEST_POWER;
        double frontLeft = gamepad1.x ? p : 0.0;
        double frontRight = gamepad1.y ? p : 0.0;
        double backLeft = gamepad1.a ? p : 0.0;
        double backRight = gamepad1.b ? p : 0.0;

        if (gamepad1.dpad_up) {
            frontLeft = p;
            frontRight = p;
            backLeft = p;
            backRight = p;
        }

        drive.setWheelPowers(frontLeft, frontRight, backLeft, backRight);

        telemetry.addLine("Lift the robot so the wheels are off the ground.");
        telemetry.addLine("Hold one button. That wheel must spin so it would roll the robot FORWARD (toward its front).");
        telemetry.addLine("X = front left · Y = front right · A = back left · B = back right · D-pad up = all 4");
        telemetry.addLine("Wrong way? Flip it in Panels → DriveConfig (*_REVERSED). Wrong WHEEL spins? The config port is wrong.");
        telemetry.addData("front_left_motor  reversed", DriveConfig.FRONT_LEFT_REVERSED);
        telemetry.addData("front_right_motor reversed", DriveConfig.FRONT_RIGHT_REVERSED);
        telemetry.addData("back_left_motor   reversed", DriveConfig.BACK_LEFT_REVERSED);
        telemetry.addData("back_right_motor  reversed", DriveConfig.BACK_RIGHT_REVERSED);
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
    }
}
