package org.firstinspires.ftc.teamcode.subsystems.Byebye;

/** Normalized commands only. Physical travel must be measured externally. */
public final class GearboxSteps {
    private GearboxSteps() {}
    public static int next(int step, boolean positive) {
        return Math.max(-25, Math.min(25, step + (positive ? 1 : -1)));
    }
    public static double single(int step) { return (500 + step) / 1000.0; }
    public static boolean valid(double[] poses) {
        if (!TurretTracker.calibrated(poses)) return false;
        for (double p : poses) if (p < .475 || p > .525) return false;
        return true;
    }
    public static double pair(double[] poses, int step) {
        if (!valid(poses) || step < -25 || step > 25) throw new IllegalArgumentException();
        return poses[1] + (poses[step < 0 ? 0 : 2] - poses[1]) * Math.abs(step) / 25.0;
    }
}

