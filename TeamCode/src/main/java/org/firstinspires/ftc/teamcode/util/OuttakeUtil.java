package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.PinpointOdometry;
import org.firstinspires.ftc.teamcode.subsystems.turret;

import java.util.Locale;

/**
 * FTC port of AlphaZ's OuttakeUtil ballistic aiming calculator.
 * Uses FTC / Pinpoint units (inches, CCW radians for robot heading, degrees for angles)
 * and maps turret angles through {@link turret} (0.99:1 dual 355 deg servos).
 *
 * Fixes two bugs from the original AlphaZ file:
 *  - Keeps gravity in in/s^2 (386.0886) instead of overwriting it with m/s^2.
 *  - Keeps hoodAngle in radians when calling Math.cos() / Math.tan().
 */
public class OuttakeUtil {

    // ===== Target & Geometry (inches, degrees) =====
    public double GOAL_POSE_X = 60.0;
    public double GOAL_POSE_Y = 24.0;
    /** Vertical height from shooter exit to hoop center (inches). */
    public double GOAL_POSE_Z = 36.0;

    /** Desired entry angle at the hoop (deg): 0 = flat, -90 = straight down. */
    public double SCORE_ENTRY_ANGLE_DEG = -70.0;

    /** Hood launch angle range (deg from horizontal). */
    public double HOOD_MIN_ANGLE_DEG = 31.0;
    public double HOOD_MAX_ANGLE_DEG = 51.0;

    /** Hood servo positions corresponding to HOOD_MIN_ANGLE_DEG and HOOD_MAX_ANGLE_DEG. */
    public double HOOD_MIN_SERVO_POS = 0.0;
    public double HOOD_MAX_SERVO_POS = 1.0;

    /** Turret pivot offset from robot center (inches, +X forward / +Y left). */
    public double TURRET_OFFSET_X = 0.0;
    public double TURRET_OFFSET_Y = 0.0;

    // ===== Flywheel Conversion =====
    /** Flywheel radius in inches (~48 mm = 1.89 in). */
    public double WHEEL_RADIUS_IN = 1.89;
    /** Ball exit speed / flywheel surface speed transfer ratio (0 < eff <= 1). */
    public double SHOOTER_EFFICIENCY = 0.50;
    /** Encoder ticks per motor revolution (28 for bare goBILDA 6000 RPM). */
    public double FLYWHEEL_TICKS_PER_REV = 28.0;
    /** Motor revolutions per 1.0 flywheel revolution. */
    public double FLYWHEEL_GEAR_RATIO = 1.0;

    /** Standard gravity in inches/s^2 (9.80665 * 100 / 2.54). */
    public static final double GRAVITY_IN_S2 = 386.0886;

    // ===== Computed Outputs =====
    private double distanceIn = 0.0;
    private double hoodAngleDeg = 0.0;
    private double shooterSpeedInPerSec = 0.0;
    private double turretAngleDeg = 0.0;
    private boolean shotValid = false;

    /**
     * Convenience overload that reads pose from Pinpoint and current angle from {@link turret}.
     * Does nothing if odometry is null or not READY.
     */
    public void update(PinpointOdometry odom, turret turretSubsystem) {
        if (odom == null || !odom.ready()) {
            shotValid = false;
            shooterSpeedInPerSec = 0.0;
            return;
        }
        double curTurretDeg = turretSubsystem != null ? turretSubsystem.getCurrentAngleDeg() : turretAngleDeg;
        update(odom.getX(), odom.getY(), odom.getHeading(), curTurretDeg);
    }

    /** Convenience overload using the last computed turret angle as the current angle. */
    public void update(double robotXIn, double robotYIn, double robotHeadingRad) {
        update(robotXIn, robotYIn, robotHeadingRad, turretAngleDeg);
    }

    /**
     * Recomputes turret angle, hood angle, and launch speed from robot pose (inches, CCW rad).
     * Turret angle is routed through {@link turret#shortestPathInRange(double, double)} so it
     * respects your 0.99:1 dual-servo wire limits.
     */
    public void update(double robotXIn, double robotYIn, double robotHeadingRad, double currentTurretDeg) {
        if (!Double.isFinite(robotXIn) || !Double.isFinite(robotYIn) || !Double.isFinite(robotHeadingRad)) {
            shotValid = false;
            shooterSpeedInPerSec = 0.0;
            return;
        }

        // Rotate turret offset from robot frame (+X forward, +Y left) into field frame (CCW)
        double cosH = Math.cos(robotHeadingRad);
        double sinH = Math.sin(robotHeadingRad);
        double turretX = robotXIn + TURRET_OFFSET_X * cosH - TURRET_OFFSET_Y * sinH;
        double turretY = robotYIn + TURRET_OFFSET_X * sinH + TURRET_OFFSET_Y * cosH;

        double dx = GOAL_POSE_X - turretX;
        double dy = GOAL_POSE_Y - turretY;
        distanceIn = Math.hypot(dx, dy);

        // Relative turret angle in degrees (0 = straight forward, + = CCW / left)
        double rawTurretDeg = Math.toDegrees(Math.atan2(dy, dx) - robotHeadingRad);
        turretAngleDeg = turret.shortestPathInRange(currentTurretDeg, rawTurretDeg);

        // Ballistic hood angle and launch speed (all trig in radians)
        double minHoodRad = Math.toRadians(Math.min(HOOD_MIN_ANGLE_DEG, HOOD_MAX_ANGLE_DEG));
        double maxHoodRad = Math.toRadians(Math.max(HOOD_MIN_ANGLE_DEG, HOOD_MAX_ANGLE_DEG));
        double entryRad = Math.toRadians(SCORE_ENTRY_ANGLE_DEG);

        if (distanceIn < 1.0) {
            hoodAngleDeg = Math.toDegrees(maxHoodRad);
            shooterSpeedInPerSec = 0.0;
            shotValid = false;
            return;
        }

        double hoodAngleRad = Range.clip(
                Math.atan((2.0 * GOAL_POSE_Z / distanceIn) - Math.tan(entryRad)),
                minHoodRad, maxHoodRad);
        hoodAngleDeg = Math.toDegrees(hoodAngleRad);

        double cosHood = Math.cos(hoodAngleRad);
        double denom = 2.0 * cosHood * cosHood * (distanceIn * Math.tan(hoodAngleRad) - GOAL_POSE_Z);
        if (denom > 1e-6 && Double.isFinite(denom)) {
            double speed = Math.sqrt((GRAVITY_IN_S2 * distanceIn * distanceIn) / denom);
            if (Double.isFinite(speed)) {
                shooterSpeedInPerSec = speed;
                shotValid = true;
                return;
            }
        }

        shooterSpeedInPerSec = 0.0;
        shotValid = false;
    }

    /** Clamped dual-servo target position (0.01..0.84) via {@link turret} (0.99:1 ratio). */
    public double getTurretTargetPosition() {
        return turret.degToServoPos(turretAngleDeg);
    }

    /** Hood servo target position linearly mapped from [HOOD_MIN_ANGLE_DEG, HOOD_MAX_ANGLE_DEG]. */
    public double getHoodTargetPosition() {
        double span = HOOD_MAX_ANGLE_DEG - HOOD_MIN_ANGLE_DEG;
        if (Math.abs(span) < 1e-6) {
            return Range.clip(HOOD_MIN_SERVO_POS, 0.0, 1.0);
        }
        double t = Range.clip((hoodAngleDeg - HOOD_MIN_ANGLE_DEG) / span, 0.0, 1.0);
        double pos = HOOD_MIN_SERVO_POS + t * (HOOD_MAX_SERVO_POS - HOOD_MIN_SERVO_POS);
        return Range.clip(pos, 0.0, 1.0);
    }

    /** Flywheel target speed in RPM (0 if shot is invalid). */
    public double getShooterTargetRpm() {
        if (!shotValid || WHEEL_RADIUS_IN <= 1e-6 || SHOOTER_EFFICIENCY <= 1e-6) {
            return 0.0;
        }
        double circumferenceIn = 2.0 * Math.PI * WHEEL_RADIUS_IN;
        return (shooterSpeedInPerSec * 60.0) / (circumferenceIn * SHOOTER_EFFICIENCY);
    }

    /** Flywheel target speed in encoder ticks per second (for DcMotorEx.setVelocity). */
    public double getShooterTargetSpeed() {
        return getShooterTargetRpm() * FLYWHEEL_GEAR_RATIO * FLYWHEEL_TICKS_PER_REV / 60.0;
    }

    public double getTurretAngleDeg()       { return turretAngleDeg; }
    public double getHoodAngleDeg()         { return hoodAngleDeg; }
    public double getShooterSpeedInPerSec() { return shooterSpeedInPerSec; }
    public double getDistanceIn()           { return distanceIn; }
    public boolean isShotValid()            { return shotValid; }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("OUTTAKE UTIL",
                String.format(Locale.US, "d=%.1fin  turret=%.1fdeg (pos=%.3f)  hood=%.1fdeg (%.2f)  rpm=%.0f  valid=%s",
                        distanceIn, turretAngleDeg, getTurretTargetPosition(),
                        hoodAngleDeg, getHoodTargetPosition(), getShooterTargetRpm(), shotValid));
    }
}
