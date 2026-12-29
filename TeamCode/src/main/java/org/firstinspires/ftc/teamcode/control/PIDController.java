package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.utils.Util;

public class PIDController {

    public interface ErrorProvider {
        double getError(double setpoint, double measurement);
    }

    public static final ErrorProvider LINEAR_ERROR =
            (setpoint, measurement) -> setpoint - measurement;

    public static final ErrorProvider ANGLE_ERROR =
            (setpoint, measurement) -> Util.angleWrap180(setpoint - measurement);

    private double kP, kI, kD;
    private double setpoint;
    private double integral;
    private double previousError;
    private long previousTime;

    private double minOutput = Double.NEGATIVE_INFINITY;
    private double maxOutput = Double.POSITIVE_INFINITY;

    private ErrorProvider errorProvider = LINEAR_ERROR;

    public PIDController(double kP, double kI, double kD) {
        setTunings(kP, kI, kD);
    }

    public void setSetpoint(double setpoint) {
        this.setpoint = setpoint;
    }

    public void setOutputLimits(double min, double max) {
        this.minOutput = min;
        this.maxOutput = max;
    }

    public void setTunings(double kP, double kI, double kD) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        reset();
    }

    public void setErrorProvider(ErrorProvider provider) {
        this.errorProvider = provider;
        reset();
    }

    public double update(double measurement) {
        long now = System.nanoTime();
        double dt = (now - previousTime) / 1e9;
        previousTime = now;
        double error = errorProvider.getError(setpoint, measurement);
        integral += error * dt;
        double derivative = dt > 0 ? (error - previousError) / dt : 0;
        previousError = error;
        double output = kP * error + kI * integral + kD * derivative;
        return Util.clamp(output, minOutput, maxOutput);
    }

    public void reset() {
        integral = 0;
        previousError = 0;
        previousTime = System.nanoTime();
    }
}