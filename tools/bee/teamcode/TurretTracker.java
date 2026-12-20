package org.firstinspires.ftc.teamcode.subsystems.Byebye;

/** Incremental visual servo for a camera that rotates with the turret.
 * Position is the last command, not a sensor measurement. */
public final class TurretTracker {
    private final double min, max;
    private final int sign;
    private double position;
    private long previous;

    public TurretTracker(double min, double center, double max, int sign) {
        if (!(0 <= min && min < center && center < max && max <= 1)
                || (sign != 1 && sign != -1)) throw new IllegalArgumentException("Invalid servo calibration");
        this.min = min;
        this.max = max;
        this.sign = sign;
        position = center;
    }

    // Virtual 0.4 / 0.5 / 0.6 correspond to the three measured poses.
    public static TurretTracker smallWindow(int sign) {
        return new TurretTracker(0.4, 0.5, 0.6, sign);
    }

    public static boolean calibrated(double[] poses) {
        if (poses == null || poses.length != 3) return false;
        for (double v : poses) if (!(v >= 0 && v <= 1)) return false;
        return (poses[1] - poses[0]) * (poses[2] - poses[1]) > 0;
    }

    public double output(double[] poses) {
        double fraction = Math.min(1, Math.abs(position - 0.5) * 10);
        return poses[1] + fraction * (poses[position < 0.5 ? 0 : 2] - poses[1]);
    }

    public double position() { return position; }

    public double update(long nowMs, boolean active, double errorDeg) {
        long dt = nowMs - previous;
        previous = nowMs;
        if (!active || dt <= 0 || dt > 100 || !Double.isFinite(errorDeg)
                || Math.abs(errorDeg) <= 0.75) return position;
        double rate = Math.max(-0.15, Math.min(0.15, errorDeg * 0.02));
        position = Math.max(min, Math.min(max, position + sign * rate * dt / 1000.0));
        return position;
    }
}
