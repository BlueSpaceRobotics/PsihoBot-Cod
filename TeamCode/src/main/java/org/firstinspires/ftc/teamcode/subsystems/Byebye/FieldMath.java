package org.firstinspires.ftc.teamcode.subsystems.Byebye;

/** Field-coordinate helpers shared by autonomous routines. Pure math, unit-testable from home. */
public final class FieldMath {
    private FieldMath() {}

    public static double mirrorX(double blueX, boolean red) {
        return red ? ByebyeConfig.FIELD_SIZE_IN - blueX : blueX;
    }

    public static double mirrorY(double blueY, boolean red) {
        return red ? ByebyeConfig.FIELD_SIZE_IN - blueY : blueY;
    }

    public static double mirrorHeadingDeg(double blueHeadingDeg, boolean red) {
        return normalizeHeadingDeg(red ? blueHeadingDeg + 180.0 : blueHeadingDeg);
    }

    public static double normalizeHeadingDeg(double deg) {
        double h = deg % 360.0;
        if (h > 180.0) h -= 360.0;
        if (h <= -180.0) h += 360.0;
        return h;
    }
}
