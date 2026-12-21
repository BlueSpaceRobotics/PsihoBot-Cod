package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * The complete shooting chain: flywheel (closed-loop RPM), transfer motors, hood/ramp/hand
 * servos, one azimuth turret servo and the front distance sensor. Shared by TeleOp and Autonomous so both use
 * the same hardware names and the same shot table.
 */
public class ShootingMechanism {
    public enum TransferMode { OFF, INTAKE, FEED, REVERSE }

    private final FlywheelController flywheel;

    private final DcMotor transferFront;
    private final DcMotor transferBack;
    private final Servo hoodServo;
    private final Servo rampServo;
    private final Servo handServo;
    private final Servo turela;
    private final DistanceSensor distanceSensor;
    private final VoltageSensor batteryVoltage;

    private final ElapsedTime voltageTimer = new ElapsedTime();

    private double voltage = ByebyeConfig.NOMINAL_VOLTAGE;
    private TransferMode transferMode = TransferMode.OFF;
    private boolean rampToggled = false;
    private boolean handToggled = false;
    private double rampPos = ByebyeConfig.RAMP_POS_A;
    private double handPos = ByebyeConfig.MANUTA_POS_A;
    private double hoodPos = ByebyeConfig.ANGLE_START;
    private double turretPos = ByebyeConfig.TURELA_POS;

    public ShootingMechanism(HardwareMap hardwareMap) {
        DcMotorEx outtakeMotor = hardwareMap.get(DcMotorEx.class, ByebyeConfig.OUTTAKE_MOTOR);
        flywheel = new FlywheelController(outtakeMotor);

        transferFront = hardwareMap.dcMotor.get(ByebyeConfig.TRANSFER_FRONT_MOTOR);
        transferFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferFront.setDirection(DcMotorSimple.Direction.REVERSE);

        transferBack = hardwareMap.dcMotor.get(ByebyeConfig.TRANSFER_BACK_MOTOR);
        transferBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferBack.setDirection(DcMotorSimple.Direction.FORWARD);

        hoodServo = hardwareMap.servo.get(ByebyeConfig.ANGLE_SERVO);
        hoodServo.setPosition(hoodPos);

        rampServo = hardwareMap.servo.get(ByebyeConfig.RAMP_SERVO);
        rampServo.setPosition(rampPos);

        handServo = hardwareMap.servo.get(ByebyeConfig.HAND_SERVO);
        handServo.setPosition(handPos);

        turela = hardwareMap.tryGet(Servo.class, ByebyeConfig.TURELA_SERVO);
        if (turela != null) {
            turretPos = Range.clip(turretPos, ByebyeConfig.TURELA_MIN, ByebyeConfig.TURELA_MAX);
            turela.setPosition(turretPos);
        }

        distanceSensor = hardwareMap.get(DistanceSensor.class, ByebyeConfig.DISTANCE_SENSOR);

        VoltageSensor sensor = null;
        for (VoltageSensor v : hardwareMap.getAll(VoltageSensor.class)) {
            sensor = v;
            break;
        }
        batteryVoltage = sensor;
        readVoltage();
        voltageTimer.reset();
    }

    private void readVoltage() {
        if (batteryVoltage == null) return;
        double v = batteryVoltage.getVoltage();
        if (v > 1) voltage = v;
    }

    /** Call once per loop after clearing the Lynx bulk cache. */
    public void update() {
        if (voltageTimer.milliseconds() >= ByebyeConfig.VOLTAGE_READ_INTERVAL_MS) {
            readVoltage();
            voltageTimer.reset();
        }
        flywheel.update(voltage);

        switch (transferMode) {
            case INTAKE:
            case FEED:
                transferFront.setPower(ByebyeConfig.INTAKE_FRONT_POWER);
                transferBack.setPower(ByebyeConfig.INTAKE_BACK_POWER);
                break;
            case REVERSE:
                transferFront.setPower(ByebyeConfig.REVERSE_FRONT_POWER);
                transferBack.setPower(ByebyeConfig.REVERSE_BACK_POWER);
                break;
            default:
                transferFront.setPower(0);
                transferBack.setPower(0);
        }
    }

    // ---------------------------------------------------------------- flywheel

    public void setTargetRpm(double rpm) {
        flywheel.setTargetRpm(Range.clip(rpm, 0.0, ByebyeConfig.LAUNCHER_MAX_RPM));
    }

    public void adjustTargetRpm(double delta) {
        setTargetRpm(flywheel.getTargetRpm() + delta);
    }

    /** Applies the distance -> RPM / hood table; returns true if the distance was valid. */
    public boolean setShotForDistance(double distanceIn, boolean applyHood) {
        if (Double.isNaN(distanceIn) || Double.isInfinite(distanceIn)) return false;
        setTargetRpm(ShotInterpolator.rpmFor(distanceIn));
        if (applyHood) setHood(ShotInterpolator.hoodFor(distanceIn));
        return true;
    }

    public double getTargetRpm() { return flywheel.getTargetRpm(); }
    public double getMeasuredRpm() { return flywheel.getMeasuredRpm(); }
    public double getFlywheelPower() { return flywheel.getPower(); }
    public boolean isAtSpeed() { return flywheel.isAtSpeed(); }
    public boolean hasEncoderFault() { return flywheel.hasEncoderFault(); }
    public FlywheelController getFlywheel() { return flywheel; }
    public double getVoltage() { return voltage; }

    // ---------------------------------------------------------------- transfer

    public void setTransferMode(TransferMode mode) {
        transferMode = mode;
    }

    public TransferMode getTransferMode() { return transferMode; }

    public double getDistanceMm() {
        return distanceSensor.getDistance(DistanceUnit.MM);
    }

    // ---------------------------------------------------------------- servos

    public void setHood(double position) {
        double clipped = Range.clip(position, ByebyeConfig.ANGLE_MIN, ByebyeConfig.ANGLE_MAX);
        if (Math.abs(clipped - hoodPos) > 0.004) {
            hoodPos = clipped;
            hoodServo.setPosition(hoodPos);
        }
    }

    public void adjustHood(double delta) {
        setHood(hoodPos + delta);
    }

    public double getHood() { return hoodPos; }

    /** Set the single turret's azimuth servo position, clipped to its configured safe range. */
    public void setTurretPosition(double position) {
        if (turela == null) return;
        double clipped = Range.clip(position, ByebyeConfig.TURELA_MIN, ByebyeConfig.TURELA_MAX);
        if (Math.abs(clipped - turretPos) > 0.004) {
            turretPos = clipped;
            turela.setPosition(turretPos);
        }
    }

    public void adjustTurret(double delta) {
        setTurretPosition(turretPos + delta);
    }

    public double getTurretPosition() { return turretPos; }

    public void toggleRamp() {
        rampToggled = !rampToggled;
        setRampDeployed(rampToggled);
    }

    /** B is the deployed/collecting position; A is the stowed position. */
    public void setRampDeployed(boolean deployed) {
        rampToggled = deployed;
        rampPos = deployed ? ByebyeConfig.RAMP_POS_B : ByebyeConfig.RAMP_POS_A;
        rampServo.setPosition(rampPos);
    }

    public void toggleHand() {
        handToggled = !handToggled;
        handPos = handToggled ? ByebyeConfig.MANUTA_POS_B : ByebyeConfig.MANUTA_POS_A;
        handServo.setPosition(handPos);
    }

    public double getRampPos() { return rampPos; }
    public double getHandPos() { return handPos; }
    public boolean hasTurela() { return turela != null; }

    public void stop() {
        flywheel.stop();
        transferMode = TransferMode.OFF;
        transferFront.setPower(0);
        transferBack.setPower(0);
        setRampDeployed(false);
    }
}
