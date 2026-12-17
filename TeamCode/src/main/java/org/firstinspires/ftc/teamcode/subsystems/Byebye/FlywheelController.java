package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Flywheel velocity control:
 *   power = (kS*sign + kV*targetRpm) * (12V / battery)  +  PID(targetRpm - measuredRpm)
 *
 * The feed-forward does ~all the work, the PID only trims the remaining error, so the
 * flywheel recovers quickly after each shot and doesn't hunt.
 *
 * Gains below are STARTING POINTS. Run the "Byebye Outtake Tuner" OpMode to measure kV/kS
 * and tune kP/kI/kD, then paste the results into the DEFAULT_* constants.
 */
public class FlywheelController {
    // ----- Gains (power per rpm). kV default = 1 / free-speed rpm -----
    public static final double DEFAULT_KV = 1.0 / 6000.0;
    public static final double DEFAULT_KS = 0.0;
    public static final double DEFAULT_KP = 0.0004;
    public static final double DEFAULT_KI = 0.0;
    public static final double DEFAULT_KD = 0.0;

    // ----- Motor / flywheel -----
    /** Encoder ticks per FLYWHEEL revolution (bare 6000rpm goBILDA = 28; multiply by any gearing). */
    public static final double TICKS_PER_REV = ByebyeConfig.FLYWHEEL_TICKS_PER_REV;
    public static final double REFERENCE_VOLTAGE = ByebyeConfig.NOMINAL_VOLTAGE;

    // ----- "Ready to shoot" detection -----
    public double kV = ByebyeConfig.FLYWHEEL_KV;
    public double kS = ByebyeConfig.FLYWHEEL_KS;

    private final PidfController pid = new PidfController(ByebyeConfig.FLYWHEEL_KP, ByebyeConfig.FLYWHEEL_KI, ByebyeConfig.FLYWHEEL_KD);
    private final DcMotorEx motor;
    private final ElapsedTime atSpeedTimer = new ElapsedTime();
    private final ElapsedTime faultTimer = new ElapsedTime();

    private double targetRpm = 0;
    private double measuredRpm = 0;
    private double power = 0;
    private boolean atSpeed = false;
    private boolean encoderFault = false;
    private boolean openLoop = false;
    private double openLoopPower = 0;

    public FlywheelController(DcMotorEx motor) {
        this.motor = motor;
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // FLOAT (not BRAKE): a braking flywheel undershoots when you lower the target
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        pid.integralLimit = 0.15;
    }

    public PidfController getPid() {
        return pid;
    }

    public void resetController() {
        pid.reset();
    }

    public void setTargetRpm(double rpm) {
        openLoop = false;
        if (rpm != targetRpm) {
            targetRpm = rpm;
            atSpeed = false;
            atSpeedTimer.reset();
        }
    }

    /** Bypass the controller (used by the characterization routine). */
    public void setOpenLoop(double p) {
        openLoop = true;
        openLoopPower = p;
    }

    /** Call exactly once per loop. */
    public void update(double voltage) {
        measuredRpm = motor.getVelocity() * 60.0 / TICKS_PER_REV;

        if (openLoop) {
            power = Range.clip(openLoopPower, -1.0, 1.0);
            motor.setPower(power);
            atSpeed = false;
            return;
        }

        if (targetRpm == 0) {
            pid.reset();
            power = 0;
            motor.setPower(0);
            atSpeed = false;
            encoderFault = false;
            faultTimer.reset();
            return;
        }

        double vScale = REFERENCE_VOLTAGE / Math.max(voltage, ByebyeConfig.MIN_VOLTAGE_FOR_COMP);
        double ff = (kV * targetRpm + Math.signum(targetRpm) * kS) * vScale;
        double correction = pid.calculate(targetRpm - measuredRpm, 0);

        // Encoder safety: lots of power but no/negative speed = unplugged or reversed encoder.
        // Without this the PID would wind the power up to 100%.
        boolean notSpinning = Math.abs(measuredRpm) < 50;
        boolean spinningWrongWay = power * measuredRpm < 0 && Math.abs(measuredRpm) > 200;
        if (Math.abs(power) > 0.3 && (notSpinning || spinningWrongWay)) {
            if (faultTimer.milliseconds() > 800) encoderFault = true;
        } else {
            faultTimer.reset();
        }

        if (encoderFault) {
            power = Range.clip(ff, -1.0, 1.0);   // open-loop fallback
            atSpeed = false;
        } else {
            power = Range.clip(ff + correction, -1.0, 1.0);
            double tol = Math.max(ByebyeConfig.FLYWHEEL_TOLERANCE_RPM,
                    ByebyeConfig.FLYWHEEL_TOLERANCE_FRACTION * Math.abs(targetRpm));
            if (Math.abs(targetRpm - measuredRpm) <= tol) {
                if (atSpeedTimer.milliseconds() >= ByebyeConfig.FLYWHEEL_AT_SPEED_HOLD_MS) atSpeed = true;
            } else {
                atSpeedTimer.reset();
                atSpeed = false;
            }
        }
        motor.setPower(power);
    }

    public void stop() {
        targetRpm = 0;
        openLoop = false;
        atSpeed = false;
        motor.setPower(0);
    }

    public double getTargetRpm() { return targetRpm; }
    public double getMeasuredRpm() { return measuredRpm; }
    public double getPower() { return power; }
    public boolean isAtSpeed() { return atSpeed; }
    public boolean hasEncoderFault() { return encoderFault; }
}
