package org.firstinspires.ftc.teamcode.subsystems.Byebye;

public final class ShotInterpolator {
    private ShotInterpolator() {}

    static final double[] DIST_IN = {36, 60, 84, 108};
    static final double[] POWER   = {0.70, 0.72, 0.76, 0.80};
    static final double[] HOOD    = {0.60, 0.60, 0.60, 0.60};

    public static double powerFor(double distanceIn) {
        return interpolate(distanceIn, POWER);
    }

    public static double rpmFor(double distanceIn) {
        return ShotTable.rpmFor(distanceIn);
    }

    public static double hoodFor(double distanceIn) {
        return interpolate(distanceIn, HOOD);
    }

    private static double interpolate(double d, double[] ys) {
        int n = DIST_IN.length;
        if (d <= DIST_IN[0]) return ys[0];
        if (d >= DIST_IN[n - 1]) return ys[n - 1];
        for (int i = 1; i < n; i++) {
            if (d <= DIST_IN[i]) {
                double t = (d - DIST_IN[i - 1]) / (DIST_IN[i] - DIST_IN[i - 1]);
                return ys[i - 1] + t * (ys[i] - ys[i - 1]);
            }
        }
        return ys[n - 1];
    }
}
