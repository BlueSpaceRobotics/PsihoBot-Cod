package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrivePetru;


@TeleOp(name = "PsihoBotFieldView")
public class PsihoBotFieldView extends OpMode {
    // The outtake power you set with the bumpers means "power at this voltage".
    // If you tune your shots with a fresh battery at ~13 V, set this to 13.0.
    static final double REFERENCE_VOLTAGE = 12.0;
    // How long the B-button cycle runs, in seconds
    static final double CYCLE_SECONDS = 10;

    private DcMotor outtakeMotor;
    final MecanumDrivePetru drive = new MecanumDrivePetru();
    IMU imu;
    VoltageSensor batteryVoltage;
    double velocityOuttake = 0;
    boolean lastRightBumper = false;
    boolean lastLeftBumper = false;
    boolean lastDpadUp = false;
    boolean lastDpadDown = false;
    private Servo UnghiServo;
    double positionUnghiServo = 0.6;
    private DcMotor spate_transfer;
    private DcMotor fata_transfer;
    double vitezaTransferFata = 0;
    double vitezaTransferSpate = 0;
    boolean apasatTransfer = false;
    private Servo servoRampa;
    double pozitieServoRampa = 0.2;
    boolean apasatServoRampa = false;
    private Servo servoManutaTransfer;
    boolean apasatServoManutaTransfer = false;
    double pozitieServoManutaTransfer = 0.4;
    //GoBildaPinpointDriver odometrie;
    boolean apasatTransferReverse = false;
    ElapsedTime cycleTimer = new ElapsedTime();
    boolean cycleRunning = false;

    @Override
    public void init() {
        outtakeMotor = hardwareMap.dcMotor.get("outtake");
        outtakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        UnghiServo = hardwareMap.servo.get("Unghi_Servo");
        drive.init(hardwareMap);
        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot revHubOrientationOnRobot = new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);
        imu.initialize(new IMU.Parameters(revHubOrientationOnRobot));
        spate_transfer = hardwareMap.dcMotor.get("spate_transfer");
        spate_transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        spate_transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fata_transfer = hardwareMap.dcMotor.get("fata_transfer");
        fata_transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fata_transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fata_transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        spate_transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        servoRampa = hardwareMap.servo.get("servoRampa");
        servoRampa.setPosition(pozitieServoRampa);
        servoManutaTransfer = hardwareMap.servo.get("ServoManutaTransfer");
        servoManutaTransfer.setPosition(pozitieServoManutaTransfer);
        batteryVoltage = hardwareMap.voltageSensor.iterator().next();
        //servoManutaTransfer.setDirection(Servo.Direction.REVERSE);
        //odometrie = hardwareMap.get(GoBildaPinpointDriver.class, "Odometrie");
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
            velocityOuttake += 0.05;
        }
        if (gamepad1.left_bumper && !lastLeftBumper) {
            velocityOuttake -= 0.05;
        }
        if (gamepad1.dpad_up && !lastDpadUp)
            positionUnghiServo += 0.1;
        if (gamepad1.dpad_down && !lastDpadDown)
            positionUnghiServo -= 0.1;

        positionUnghiServo = Math.max(0, Math.min(1.0, positionUnghiServo));
        velocityOuttake = Math.max(-1.0, Math.min(1.0, velocityOuttake));

        if (gamepad1.y && !apasatTransfer && vitezaTransferFata == 0 && vitezaTransferSpate == 0) {
            vitezaTransferFata = -1;
            vitezaTransferSpate = -1;
        } else if (gamepad1.y && !apasatTransfer && vitezaTransferFata == -1 && vitezaTransferSpate == -1) {
            vitezaTransferFata = 0;
            vitezaTransferSpate = 0;
        }
        if (gamepad1.a && !apasatTransferReverse && vitezaTransferFata == 0 && vitezaTransferSpate == 0) {
            vitezaTransferSpate = 1;
            vitezaTransferFata = 0.5;
        } else if (gamepad1.a && !apasatTransferReverse && vitezaTransferFata == 0.5 && vitezaTransferSpate == 1) {
            vitezaTransferFata = 0;
            vitezaTransferSpate = 0;
        }
        apasatTransferReverse = gamepad1.a;
        apasatTransfer = gamepad1.y;

        if (gamepad1.x && !apasatServoRampa && pozitieServoRampa == 0.4) {
            pozitieServoRampa = 0.2;
        } else if (gamepad1.x && !apasatServoRampa && pozitieServoRampa == 0.2) {
            pozitieServoRampa = 0.4;
        }
        apasatServoRampa = gamepad1.x;

        if(gamepad1.b && !apasatServoManutaTransfer && pozitieServoManutaTransfer == 0.4)
            pozitieServoManutaTransfer = 0.2;
        else if(gamepad1.b && !apasatServoManutaTransfer && pozitieServoManutaTransfer == 0.2)
            pozitieServoManutaTransfer = 0.4;
        apasatServoManutaTransfer = gamepad1.b;

        /*if (gamepad1.bWasPressed()) {
            if (!apasatServoManutaTransfer) {
                servoManutaTransfer.setPosition(0.7);
                apasatServoManutaTransfer = !apasatServoManutaTransfer;
            } else {
                servoManutaTransfer.setPosition(0.5);
                apasatServoManutaTransfer = !apasatServoManutaTransfer;
            }
        }*/



        // Scale outtake power by battery voltage so shots stay consistent as the battery drains
        double voltage = batteryVoltage.getVoltage();
        double outtakePower = velocityOuttake * REFERENCE_VOLTAGE / voltage;
        outtakePower = Math.max(-1.0, Math.min(1.0, outtakePower));

        servoManutaTransfer.setPosition(pozitieServoManutaTransfer);
        servoRampa.setPosition(pozitieServoRampa);
        outtakeMotor.setPower(outtakePower);
        UnghiServo.setPosition(positionUnghiServo);
        fata_transfer.setPower(vitezaTransferFata);
        spate_transfer.setPower(vitezaTransferSpate);

        lastRightBumper = gamepad1.right_bumper;
        lastLeftBumper = gamepad1.left_bumper;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;

        telemetry.addData("Pozitie Servo Rampa", pozitieServoRampa);
        telemetry.addData("Pozitie Servo Manuta Transfer", servoManutaTransfer.getPosition());
        telemetry.addData("Viteza Transfer Fata", vitezaTransferFata);
        telemetry.addData("Viteza transfer Spate", vitezaTransferSpate);
        telemetry.addData("Positie Unghi Servo", positionUnghiServo);
        telemetry.addData("Velocity Outtake (setting)", velocityOuttake);
        telemetry.addData("Outtake power (compensated)", outtakePower);
        telemetry.addData("Battery voltage", voltage);
        telemetry.addData("Cycle running", cycleRunning);
        telemetry.update();
    }
}