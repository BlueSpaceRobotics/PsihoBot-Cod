package org.firstinspires.ftc.teamcode.util;
public class RGBController {
    private double t;
    private double s;
    private double l;
    private double step;
    public RGBController(double step) {
        this.t = 0;
        this.s = 1;
        this.l = 0.5;
        this.step = step;
    }
    public int[] update() {
        double r, g, b;
        this.t = (this.t + this.step)%1;
        if (s == 0) {
            r = g = b = l;
        } else {
            double q = (l < 0.5) ? (l * (1 + s)) : (l + s - l * s);
            double p = 2 * l - q;
            r = hueToRgb(p, q, t + 1 / 3.0f);
            g = hueToRgb(p, q, t);
            b = hueToRgb(p, q, t - 1 / 3.0f);
        }
        return new int[]{(int) Math.round(r * 255), (int) Math.round(g * 255), (int) Math.round(b * 255)};
    }

    private double hueToRgb(double p, double q, double t) {
        if (t < 0) t += 1;
        if (t > 1) t -= 1;
        if (t < 1 / 6.0f) return p + (q - p) * 6 * t;
        if (t < 1 / 2.0f) return q;
        if (t < 2 / 3.0f) return p + (q - p) * (2 / 3.0f - t) * 6;
        return p;
    }
}