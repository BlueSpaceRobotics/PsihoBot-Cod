package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrivePetru;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;



@TeleOp(name = "PsihoBotFieldView")
public class PsihoBotFieldView extends OpMode {
    // The outtake power you set with the bumpers means "power at this voltage".
    static final double REFERENCE_VOLTAGE = 12.0;
    // How long B runs the transfer into the outtake (seconds)
    static final double TIMP_TRANSFER_OUTTAKE = 3.5;
    // A ball closer than this (mm) to a distance sensor counts as "detected"
    static final double DISTANTA_MINGE = 20;
    // The front sensor must see a ball this long (seconds, without a break) to stop the transfer.
    // A ball just rolling past the sensor is shorter than this and is ignored.
    static final double TIMP_MINGE_FATA = 2.0;

    // Control Hub mounting. Hub stands on its edge, USB ports point UP.
    // LOGO = which way the big REV-logo face looks, seen from behind the robot:
    // FORWARD, BACKWARD, LEFT or RIGHT. If Pitch/Roll aren't ~0 at rest, try the next one.
    static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIR =
            RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD;
    static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIR =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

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
    // Normal transfer (Y / A). Set here, applied to the motors once at the end of loop()
    double vitezaTransferFata = 0;
    double vitezaTransferSpate = 0;
    // Transfer into the outtake (B). Used instead of the ones above while it is running
    double vitezaTransferOuttakeFata = 0;
    double vitezaTransferOuttakeSpate = 0;
    boolean transferOuttakePornit = false;
    double pozitieManutaInainte = 0.4;     // servo position before B was pressed
    ElapsedTime timerTransferOuttake = new ElapsedTime();
    boolean apasatTransfer = false;
    private Servo servoRampa;
    double pozitieServoRampa = 0.2;
    boolean apasatServoRampa = false;
    private Servo servoManutaTransfer;
    boolean apasatServoManutaTransfer = false;
    double pozitieServoManutaTransfer = 0.4;
    boolean apasatTransferReverse = false;
    DistanceSensor senzorDistantaFata;
    DistanceSensor senzorDistantaSpate;
    double distantaSpate;
    double  distantaFata;
    boolean mingeFataVazuta = false;       // front sensor currently sees a ball
    ElapsedTime timerMingeFata = new ElapsedTime();   // how long it has seen it

    // For debugging: what field-centric actually sends to the drive
    double lastNewForward = 0, lastNewRight = 0;

    @Override
    public void init() {
        outtakeMotor = hardwareMap.dcMotor.get("outtake");
        outtakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        UnghiServo = hardwareMap.servo.get("Unghi_Servo");
        UnghiServo.setPosition(positionUnghiServo);
        drive.init(hardwareMap);
        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot revHubOrientationOnRobot =
                new RevHubOrientationOnRobot(LOGO_DIR, USB_DIR);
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
        senzorDistantaFata = hardwareMap.get(DistanceSensor.class, "senzorDistantaFata");
        senzorDistantaSpate = hardwareMap.get(DistanceSensor.class, "senzorDistantaSpate");
    }

    @Override
    public void start() {
        // Robot must be pointing "forward" when you press Start
        imu.resetYaw();
    }

    private void driveFieldRelative(double forward, double right, double rotate) {
        double robotAngle = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(forward, right);
        theta = AngleUnit.normalizeRadians(theta - robotAngle);
        double newForward = r * Math.sin(theta);
        double newRight = r * Math.cos(theta);
        lastNewForward = newForward;
        lastNewRight = newRight;
        drive.drive(newForward, newRight, rotate);
    }

    @Override
    public void loop() {
        double forward = -gamepad1.left_stick_y;
        double right   =  gamepad1.left_stick_x;
        double rotate  =  gamepad1.right_stick_x;

        // Deadzone: ignore stick drift near center
        if (Math.abs(rotate)  < 0.08) rotate  = 0;
        if (Math.abs(forward) < 0.08) forward = 0;
        if (Math.abs(right)   < 0.08) right   = 0;

        // Point the robot "forward", then press Options to zero the heading
        if (gamepad1.options) imu.resetYaw();

        if (gamepad1.right_trigger > 0.5) {
            drive.drive(forward, right, rotate);          // robot-centric, for testing
        } else {
            driveFieldRelative(forward, right, rotate);   // field-centric
        }
        //Viteza Outtake
        if (gamepad1.right_bumper && !lastRightBumper) {
            velocityOuttake += 0.05;
        }
        if (gamepad1.left_bumper && !lastLeftBumper) {
            velocityOuttake -= 0.05;
        }
//        positionUnghiServo = Math.max(0, Math.min(1.0, positionUnghiServo));
        velocityOuttake = Math.max(-1.0, Math.min(1.0, velocityOuttake));
        velocityOuttake = Math.round(velocityOuttake * 20) / 20.0;   // avoid float drift

        // Y and A are ignored while B is feeding the outtake
        if (!transferOuttakePornit) {
            // Transfer Normal
            if (gamepad1.y && !apasatTransfer && vitezaTransferFata == 0 && vitezaTransferSpate == 0) {
                vitezaTransferFata = -1;
                vitezaTransferSpate = -1;
            } else if (gamepad1.y && !apasatTransfer && vitezaTransferFata == -1) {
                // Only checks fata, so Y also turns it off after the back sensor stopped spate
                vitezaTransferFata = 0;
                vitezaTransferSpate = 0;
            }

            //Transfer Reverse
            if (gamepad1.a && !apasatTransferReverse && vitezaTransferFata == 0 && vitezaTransferSpate == 0) {
                vitezaTransferSpate = 1;
                vitezaTransferFata = 0.5;
            } else if (gamepad1.a && !apasatTransferReverse && vitezaTransferFata == 0.5 && vitezaTransferSpate == 1) {
                vitezaTransferFata = 0;
                vitezaTransferSpate = 0;
            }
        }
        apasatTransfer = gamepad1.y;
        apasatTransferReverse = gamepad1.a;

        // Distance sensors: only during the normal transfer (Y), so they never block reverse or B
        distantaSpate = senzorDistantaSpate.getDistance(DistanceUnit.MM);
        distantaFata = senzorDistantaFata.getDistance(DistanceUnit.MM);
        if (vitezaTransferFata == -1) {
            // Ball at the back -> stop only spate_transfer, fata keeps pulling balls in
            if (!Double.isNaN(distantaSpate) && distantaSpate < DISTANTA_MINGE) {
                vitezaTransferSpate = 0;
            }
            // Ball at the front for TIMP_MINGE_FATA seconds -> transfer is full, stop everything
            if (!Double.isNaN(distantaFata) && distantaFata < DISTANTA_MINGE) {
                if (!mingeFataVazuta) {
                    mingeFataVazuta = true;            // just appeared: start counting
                    timerMingeFata.reset();
                } else if (timerMingeFata.seconds() >= TIMP_MINGE_FATA) {
                    vitezaTransferFata = 0;
                    vitezaTransferSpate = 0;
                    mingeFataVazuta = false;
                }
            } else {
                mingeFataVazuta = false;               // ball gone: it was just passing by
            }
        } else {
            mingeFataVazuta = false;                   // transfer not running: start fresh next time
        }

        // Servo Rampa
        if (gamepad1.x && !apasatServoRampa && pozitieServoRampa == 0.4) {
            pozitieServoRampa = 0.2;
        } else if (gamepad1.x && !apasatServoRampa && pozitieServoRampa == 0.2) {
            pozitieServoRampa = 0.4;
        }
        apasatServoRampa = gamepad1.x;


        // B: move Servo Manuta Transfer, run the transfer into the outtake for a few seconds,
        // then put the servo back and stop the transfer
        if (gamepad1.b && !apasatServoManutaTransfer && !transferOuttakePornit) {
            pozitieManutaInainte = pozitieServoManutaTransfer;
            if (pozitieServoManutaTransfer == 0.4) {
                pozitieServoManutaTransfer = 0.2;
            } else {
                pozitieServoManutaTransfer = 0.4;
            }
            vitezaTransferFata = 0;            // normal transfer off, so it doesn't restart afterwards
            vitezaTransferSpate = 0;
            vitezaTransferOuttakeFata = -1;
            vitezaTransferOuttakeSpate = -1;
            transferOuttakePornit = true;
            timerTransferOuttake.reset();
        }
        apasatServoManutaTransfer = gamepad1.b;

        if (transferOuttakePornit && timerTransferOuttake.seconds() >= TIMP_TRANSFER_OUTTAKE) {
            pozitieServoManutaTransfer = pozitieManutaInainte;
            vitezaTransferOuttakeFata = 0;
            vitezaTransferOuttakeSpate = 0;
            transferOuttakePornit = false;
        }

        // Scale outtake power by battery voltage so shots stay consistent as the battery drains
        double voltage = batteryVoltage.getVoltage();
        if (voltage < 1) voltage = REFERENCE_VOLTAGE;
        double outtakePower = velocityOuttake * REFERENCE_VOLTAGE / voltage;
        outtakePower = Math.max(-1.0, Math.min(1.0, outtakePower));

        servoManutaTransfer.setPosition(pozitieServoManutaTransfer);
        servoRampa.setPosition(pozitieServoRampa);
        outtakeMotor.setPower(outtakePower);
        UnghiServo.setPosition(positionUnghiServo);
        // Transfer motors are set in ONE place: B speeds while feeding, normal speeds otherwise
        if (transferOuttakePornit) {
            fata_transfer.setPower(vitezaTransferOuttakeFata);
            spate_transfer.setPower(vitezaTransferOuttakeSpate);
        } else {
            fata_transfer.setPower(vitezaTransferFata);
            spate_transfer.setPower(vitezaTransferSpate);
        }

        lastRightBumper = gamepad1.right_bumper;
        lastLeftBumper = gamepad1.left_bumper;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;

        // Drive debugging first, so it's visible at the top
        YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();
        telemetry.addData("DistantaSpate", distantaSpate);
        telemetry.addData("DistantaFata", distantaFata);
        telemetry.addData("Minge fata (s)", mingeFataVazuta ? timerMingeFata.seconds() : 0);
        telemetry.addData("Transfer Outtake (B)", transferOuttakePornit
                ? String.format("%.1f s ramase", TIMP_TRANSFER_OUTTAKE - timerTransferOuttake.seconds())
                : "oprit");
        telemetry.addData("Yaw", a.getYaw(AngleUnit.DEGREES));
        telemetry.addData("Pitch", a.getPitch(AngleUnit.DEGREES));
        telemetry.addData("Roll", a.getRoll(AngleUnit.DEGREES));
        telemetry.addData("Stick fwd/right", "%.2f / %.2f", forward, right);
        telemetry.addData("Rotate", rotate);
        telemetry.addData("Sent fwd/right", "%.2f / %.2f", lastNewForward, lastNewRight);
        double[] p = drive.getPowers();
        telemetry.addData("FL/FR", "%.2f / %.2f", p[0], p[1]);
        telemetry.addData("BL/BR", "%.2f / %.2f", p[2], p[3]);
        telemetry.addData("Pozitie Servo Rampa", pozitieServoRampa);
        telemetry.addData("Pozitie Servo Manuta Transfer", servoManutaTransfer.getPosition());
        telemetry.addData("Viteza Transfer Fata", vitezaTransferFata);
        telemetry.addData("Viteza transfer Spate", vitezaTransferSpate);
        telemetry.addData("Positie Unghi Servo", positionUnghiServo);
        telemetry.addData("Velocity Outtake (setting)", velocityOuttake);
        telemetry.addData("Outtake power (compensated)", outtakePower);
        telemetry.addData("Battery voltage", voltage);
        telemetry.update();
    }
}
