package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrivePetru;

@TeleOp(name = "PsihoBotFieldView")
public class PsihoBotFieldView extends OpMode {
    private DcMotorEx outtakeMotor;
    final MecanumDrivePetru drive = new MecanumDrivePetru();
    IMU imu;
    double velocityOuttake = 0;
    boolean lastRightBumper = false;
    boolean lastLeftBumper = false;
    boolean lastDpadUp = false;
    boolean lastDpadDown = false;
    private Servo UnghiServo;
    double positionUnghiServo = 0.6;
    private DcMotorEx spate_transfer;
    private DcMotorEx fata_transfer;
    double vitezaTransfer = 0;
    boolean apasatTransfer = false;
    private Servo servoRampa;
    double pozitieServoRampa = 0;
    boolean apasatServoRampa = false;
    private Servo servoManutaTransfer;
    boolean apasatServoManutaTransfer = false;
    double pozitieServoManutaTransfer = 0;

    @Override
    public void init() {
        outtakeMotor = hardwareMap.get(DcMotorEx.class, "outtake");
        outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        UnghiServo = hardwareMap.servo.get("Unghi_Servo");
        drive.init(hardwareMap);
        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot revHubOrientationOnRobot = new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);
        imu.initialize(new IMU.Parameters(revHubOrientationOnRobot));
        spate_transfer = hardwareMap.get(DcMotorEx.class, "spate_transfer");
        spate_transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        spate_transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fata_transfer = hardwareMap.get(DcMotorEx.class, "fata_transfer");
        fata_transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fata_transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        spate_transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        servoRampa = hardwareMap.servo.get("servoRampa");
        servoManutaTransfer = hardwareMap.servo.get("ServoManutaTransfer");
    }

    private void driveFieldRelative(double forward, double right, double rotate){
        double robotAngle = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(forward, right);
        theta = AngleUnit.normalizeRadians(theta-robotAngle);
        double newForward = r * Math.sin(theta);
        double newRight = r* Math.cos(theta);
        drive.drive(newForward,newRight,rotate);
    }

    @Override
    public void loop() {
        double forward = -gamepad1.left_stick_y;
        double right   =  gamepad1.left_stick_x;
        double rotate  =  gamepad1.right_stick_x;

        driveFieldRelative(forward,right,rotate);

        if (gamepad1.right_bumper && !lastRightBumper) {
            velocityOuttake += 100;
        }
        if (gamepad1.left_bumper && !lastLeftBumper) {
            velocityOuttake -= 100;
        }
        if (gamepad1.dpad_up && !lastDpadUp)
            positionUnghiServo += 0.1;
        if (gamepad1.dpad_down && !lastDpadDown)
            positionUnghiServo -= 0.1;

        positionUnghiServo = Math.max(0, Math.min(1.0, positionUnghiServo));
        velocityOuttake = Math.max(-2400, Math.min(2400, velocityOuttake));

        if (gamepad1.a && !apasatTransfer && vitezaTransfer == 0) {
            vitezaTransfer = 2000;
        } else if (gamepad1.a && !apasatTransfer && vitezaTransfer == 2000) {
            vitezaTransfer = 0;
        }
        apasatTransfer = gamepad1.a;

        if (gamepad1.x && !apasatServoRampa && pozitieServoRampa == 0) {
            pozitieServoRampa = 0.5;
        } else if (gamepad1.x && !apasatServoRampa && pozitieServoRampa == 0.5) {
            pozitieServoRampa = 0;
        }
        apasatServoRampa = gamepad1.x;

        if (gamepad1.b && !apasatServoManutaTransfer && pozitieServoManutaTransfer == 0) {
            pozitieServoManutaTransfer = 0.5;
        } else if (gamepad1.b && !apasatServoManutaTransfer && pozitieServoManutaTransfer == 0.5) {
            pozitieServoManutaTransfer = 0;
        }
        apasatServoManutaTransfer = gamepad1.b;

        servoManutaTransfer.setPosition(pozitieServoManutaTransfer);
        servoRampa.setPosition(pozitieServoRampa);
        outtakeMotor.setVelocity(velocityOuttake);
        UnghiServo.setPosition(positionUnghiServo);
        fata_transfer.setVelocity(vitezaTransfer);
        spate_transfer.setVelocity(vitezaTransfer);

        lastRightBumper = gamepad1.right_bumper;
        lastLeftBumper = gamepad1.left_bumper;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;

        telemetry.addData("Pozitie Servo Rampa", pozitieServoRampa);
        telemetry.addData("Pozitie Servo Manuta Transfer", pozitieServoManutaTransfer);
        telemetry.addData("Viteza Transfer", vitezaTransfer);
        telemetry.addData("Positie Unghi Servo", positionUnghiServo);
        telemetry.addData("Velocity Outtake", velocityOuttake);
        telemetry.addData("Outtake actual (ticks/s)", outtakeMotor.getVelocity());
        telemetry.addData("Fata transfer actual (ticks/s)", fata_transfer.getVelocity());
        telemetry.addData("Spate transfer actual (ticks/s)", spate_transfer.getVelocity());
        telemetry.update();
    }
}