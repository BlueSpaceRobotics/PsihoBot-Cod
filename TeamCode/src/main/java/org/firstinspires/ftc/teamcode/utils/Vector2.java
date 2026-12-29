package org.firstinspires.ftc.teamcode.utils;

public class Vector2 {
    public double x;
    public double y;
    public Vector2 (double x, double y) {
        this.x = x;
        this.y = y;
    }

    public static Vector2 add(Vector2 u, Vector2 v) {
        return new Vector2(u.x + v.x, u.y + v.y);
    }

    public static Vector2 sub(Vector2 u, Vector2 v) {
        return new Vector2(u.x - v.x, u.y - v.y);
    }

    public static Vector2 mul(Vector2 u, double scale) {
        return new Vector2(u.x * scale, u.y * scale);
    }

    public static double dot(Vector2 u, Vector2 v) {
        return u.x * v.x + u.y * v.y;
    }

    public static double ang(Vector2 u) { return Math.atan2(u.y, u.x); }

    public static double len2(Vector2 u) {
        return dot(u, u);
    }

    public static double len(Vector2 u) {
        return Math.sqrt(len2(u));
    }

    public static Vector2 norm(Vector2 u) {
        double l = len(u);
        if (l < 1e-9) return new Vector2(0, 0);
        return mul(u, 1.0 / l);
    }

    public static Vector2 clamp(Vector2 u, double maxLen) {
        double l = len(u);
        if (l < 1e-9) return new Vector2(0, 0);
        if (l <= maxLen) return u;
        return mul(u, maxLen / l);
    }

    public static Vector2 rotate(Vector2 u, double angle) {
        double c = Math.cos(angle);
        double s = Math.sin(angle);
        return new Vector2(u.x * c - u.y * s, u.x * s + u.y * c);
    }

    public static Vector2 lerp(Vector2 u, Vector2 v, double t) {
        return new Vector2(Util.lerp(u.x, v.x, t), Util.lerp(u.y, v.y, t));
    }
}
