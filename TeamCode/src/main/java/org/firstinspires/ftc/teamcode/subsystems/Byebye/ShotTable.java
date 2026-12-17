package org.firstinspires.ftc.teamcode.subsystems.Byebye;

public class ShotTable {
    public static double lookup(double[] xs, double[] ys, double x) {
        int n = Math.min(xs.length, ys.length);
        if (n == 0) return 0.0;
        if (n == 1 || x <= xs[0]) return ys[0];
        if (x >= xs[n - 1]) return ys[n - 1];
        for (int i = 0; i < n - 1; i++) {
            double dx = xs[i + 1] - xs[i];
            if (dx == 0) return ys[i];
            if (x <= xs[i + 1]) {
                double t = (x - xs[i]) / dx;
                return ys[i] + t * (ys[i + 1] - ys[i]);
            }
        }
        return ys[n - 1];
    }

    public static double rpmFor(double distanceInches) {
        return lookup(ByebyeConfig.SHOT_DISTANCES_IN, ByebyeConfig.SHOT_RPMS, distanceInches);
    }

    public static double hoodFor(double distanceInches) {
        return lookup(ByebyeConfig.SHOT_DISTANCES_IN, ByebyeConfig.SHOT_HOODS, distanceInches);
    }
}
