package org.firstinspires.ftc.teamcode.subsystems.Byebye;

/** Linear interpolation over the shot table in {@link ByebyeConfig} (distance in inches). */
public final class ShotInterpolator {
    private ShotInterpolator() {}

    public static boolean canUse(boolean visible, boolean pose, double error, double filtered, double raw) {
        return visible && pose && Double.isFinite(error) && inRange(filtered) && inRange(raw);
    }

    public static boolean inRange(double distance) {
        double[] x = ByebyeConfig.SHOT_DIST_IN, p = ByebyeConfig.SHOT_POWER;
        double[] r = ByebyeConfig.SHOT_RPM, h = ByebyeConfig.SHOT_HOOD;
        if (!Double.isFinite(distance) || x == null || p == null || r == null || h == null
                || x.length < 2 || p.length != x.length || r.length != x.length || h.length != x.length) return false;
        for (int i = 0; i < x.length; i++) {
            if (!Double.isFinite(x[i]) || x[i] <= 0 || (i > 0 && x[i] <= x[i-1])
                    || !(p[i] >= 0 && p[i] <= 1) || !(h[i] >= 0 && h[i] <= 1)
                    || !Double.isFinite(r[i]) || r[i] < 0) return false;
        }
        return distance >= x[0] && distance <= x[x.length-1];
    }

    public static double powerFor(double distanceIn) {
        return interpolate(distanceIn, ByebyeConfig.SHOT_POWER);
    }

    public static double rpmFor(double distanceIn) {
        return interpolate(distanceIn, ByebyeConfig.SHOT_RPM);
    }

    public static double hoodFor(double distanceIn) {
        return interpolate(distanceIn, ByebyeConfig.SHOT_HOOD);
    }

    private static double interpolate(double d, double[] ys) {
        double[] xs = ByebyeConfig.SHOT_DIST_IN;
        int n = Math.min(xs.length, ys.length);
        if (n == 0) return 0.0;
        if (n == 1 || d <= xs[0]) return ys[0];
        if (d >= xs[n - 1]) return ys[n - 1];
        for (int i = 1; i < n; i++) {
            if (d <= xs[i]) {
                double t = (d - xs[i - 1]) / (xs[i] - xs[i - 1]);
                return ys[i - 1] + t * (ys[i] - ys[i - 1]);
            }
        }
        return ys[n - 1];
    }
}
