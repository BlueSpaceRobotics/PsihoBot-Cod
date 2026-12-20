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
 * Starting gains come from ByebyeConfig.FLYWHEEL_*. Run the "Byebye Outtake Tuner" OpMode to
 * measure kV/kS and tune kP/kI/kD, then paste the results into ByebyeConfig.
 */
public class FlywheelController {

    // ----- "Ready to shoot" detection -----
    public static final double AT_SPEED_TOLERANCE_RPM = 75.0;
    public static final double AT_SPEED_TOLERANCE_FRACTION = 0.02;
    public static final long AT_SPEED_HOLD_MS = 150;

    public double kV = ByebyeConfig.FLYWHEEL_KV;
    public double kS = ByebyeConfig.FLYWHEEL_KS;

    private final PidfController pid = new PidfController(
            ByebyeConfig.FLYWHEEL_KP, ByebyeConfig.FLYWHEEL_KI, ByebyeConfig.FLYWHEEL_KD);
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

    /** Copy the current ByebyeConfig.FLYWHEEL_* gains in (so Panels edits apply live). */
    public void loadGainsFromConfig() {
        kV = ByebyeConfig.FLYWHEEL_KV;
        kS = ByebyeConfig.FLYWHEEL_KS;
        pid.kP = ByebyeConfig.FLYWHEEL_KP;
        pid.kI = ByebyeConfig.FLYWHEEL_KI;
        pid.kD = ByebyeConfig.FLYWHEEL_KD;
    }

    public PidfController getPid() {
        return pid;
    }

    public void resetController() {
        pid.reset();
    }

    public void setTargetRpm(double rpm) {
        if (openLoop) { pid.reset(); faultTimer.reset(); atSpeedTimer.reset(); }
        openLoop = false;
        if (Math.abs(rpm - targetRpm) > AT_SPEED_TOLERANCE_RPM || (rpm == 0) != (targetRpm == 0)) {
            atSpeed = false;
            atSpeedTimer.reset();
        }
        targetRpm = rpm;
    }

    /** Bypass the controller (used by the characterization routine). */
    public void setOpenLoop(double p) {
        openLoop = true;
        openLoopPower = p;
    }

    /** Call exactly once per loop. */
    public void update(double voltage) {
        double ticks = ByebyeConfig.FLYWHEEL_TICKS_PER_REV;
        measuredRpm = ticks > 0 && Double.isFinite(ticks) ? motor.getVelocity() * 60.0 / ticks : Double.NaN;
        if (!openLoop && (!Double.isFinite(measuredRpm) || !Double.isFinite(targetRpm))) {
            encoderFault = true;
            atSpeed = false;
            power = 0;
            motor.setPower(0);
            pid.reset();
            return;
        }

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

        double vScale = ByebyeConfig.NOMINAL_VOLTAGE / Math.max(voltage, 6.0);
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
            double tol = Math.max(AT_SPEED_TOLERANCE_RPM, AT_SPEED_TOLERANCE_FRACTION * Math.abs(targetRpm));
            if (Math.abs(targetRpm - measuredRpm) <= tol) {
                if (atSpeedTimer.milliseconds() >= AT_SPEED_HOLD_MS) atSpeed = true;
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
        motor.setPower(0);
    }

    public double getTargetRpm() { return targetRpm; }
    public double getMeasuredRpm() { return measuredRpm; }
    public double getPower() { return power; }
    public boolean isAtSpeed() { return atSpeed; }
    public boolean hasEncoderFault() { return encoderFault; }
}
