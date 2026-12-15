package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Small PID controller with feed-forward, filtered derivative and a clamped integral.
 * The caller passes the ERROR (setpoint - measurement), so angle wrapping is the caller's job.
 */
public class PidfController {
    public double kP, kI, kD;
    /** Clamp on the integral TERM (in output units), not on the raw integral. */
    public double integralLimit = 0.3;
    public double outputLimit = 1.0;
    /** 1.0 = raw derivative, lower = smoother but laggier. */
    public double derivativeAlpha = 0.6;

    private final ElapsedTime timer = new ElapsedTime();
    private double integral = 0;
    private double lastError = 0;
    private double dFiltered = 0;
    private boolean first = true;

    public PidfController(double kP, double kI, double kD) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
    }

    public void reset() {
        integral = 0;
        lastError = 0;
        dFiltered = 0;
        first = true;
    }

    public double calculate(double error, double feedForward) {
        double dt = timer.seconds();
        timer.reset();

        double d = 0;
        if (!first && dt > 1e-4 && dt < 0.5) {
            double raw = (error - lastError) / dt;
            dFiltered = derivativeAlpha * raw + (1.0 - derivativeAlpha) * dFiltered;
            d = dFiltered;
            if (kI != 0) {
                integral += error * dt;
                double lim = integralLimit / Math.abs(kI);
                integral = Range.clip(integral, -lim, lim);
            }
        }
        first = false;
        lastError = error;

        double out = kP * error + kI * integral + kD * d + feedForward;
        return Range.clip(out, -outputLimit, outputLimit);
    }

    public double getLastError() {
        return lastError;
    }
}
