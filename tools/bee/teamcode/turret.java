package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Locale;

public class turret {

    // ===== Hardware & Calibration =====
    public static String LEFT_NAME  = "gearboxl";
    public static String RIGHT_NAME = "gearboxr";

    /** Servo rotation per 1.0 turret rotation (0.99:1). */
    public static double GEAR_RATIO = 0.99;

    /** Full travel of your positional servo in degrees (0.0 -> 1.0). */
    public static double SERVO_RANGE_DEG = 355.0;

    /** Servo position where the turret points dead-straight forward (0 deg). */
    public static double FORWARD_POS = 0.160;

    /** Hard wire-protection stops (~3.5 deg to ~298 deg on a 355 deg servo). */
    public static double MIN_POS = 0.01;
    public static double MAX_POS = 0.84;

    /** +1 if increasing servo pos rotates turret CCW (+deg); flip to -1 if backwards. */
    public static int DIRECTION_SIGN = 1;

    /** Smooth slew rate limit (deg/s). Set <= 0 to move immediately without slewing. */
    public static double MAX_SLEW_DEG_S = 180.0;

    /** Turret pivot offset from robot center (inches, +forward / +left). */
    public static double PIVOT_FORWARD_IN = 0.0;
    public static double PIVOT_LEFT_IN    = 0.0;

    private static final long PWM_WATCHDOG_MS = 2000;

    private Servo leftGearbox;
    private Servo rightGearbox;
    private boolean ready = false;
    private String diag = "not initialized";

    private double currentDeg = 0.0;
    private double targetDeg  = 0.0;
    private double lastServoPos = FORWARD_POS;
    private double slewRateDegS = 0.0;

    private final ElapsedTime slewTimer = new ElapsedTime();
    private final ElapsedTime watchdogTimer = new ElapsedTime();

    public void init(HardwareMap hardwareMap) {
        leftGearbox  = hardwareMap.tryGet(Servo.class, LEFT_NAME);
        rightGearbox = hardwareMap.tryGet(Servo.class, RIGHT_NAME);

        boolean sameObj = leftGearbox != null && leftGearbox == rightGearbox;
        boolean samePort = leftGearbox != null && rightGearbox != null
                && leftGearbox.getController() == rightGearbox.getController()
                && leftGearbox.getPortNumber() == rightGearbox.getPortNumber();

        ready = leftGearbox != null && rightGearbox != null && !sameObj && !samePort;

        if (ready) {
            diag = "OK";
        } else {
            StringBuilder sb = new StringBuilder();
            if (leftGearbox == null) sb.append(LEFT_NAME).append(" missing/CRServo");
            if (leftGearbox == null && rightGearbox == null) sb.append(", ");
            if (rightGearbox == null) sb.append(RIGHT_NAME).append(" missing/CRServo");
            if (leftGearbox != null && rightGearbox != null) sb.append("duplicate/shared servo port");
            diag = sb.toString();
        }

        currentDeg = 0.0;
        targetDeg  = 0.0;
        slewRateDegS = 0.0;
        slewTimer.reset();
        watchdogTimer.reset();
        if (ready) {
            writeServoPos(FORWARD_POS);
        }
    }

    public boolean isReady() {
        return ready;
    }

    public String getDiag() {
        return diag;
    }

    public double getSlewRateDegS() {
        return slewRateDegS;
    }

    /** Minimum safe turret angle (deg) allowed by MIN_POS/MAX_POS. */
    public static double minAngleDeg() {
        double a = servoPosToDeg(MIN_POS);
        double b = servoPosToDeg(MAX_POS);
        return Math.min(a, b);
    }

    /** Maximum safe turret angle (deg) allowed by MIN_POS/MAX_POS. */
    public static double maxAngleDeg() {
        double a = servoPosToDeg(MIN_POS);
        double b = servoPosToDeg(MAX_POS);
        return Math.max(a, b);
    }

    /** Converts turret degrees (0 = forward) -> clamped servo position [MIN_POS, MAX_POS]. */
    public static double degToServoPos(double turretDeg) {
        double servoDegOffset = DIRECTION_SIGN * turretDeg * GEAR_RATIO;
        double pos = FORWARD_POS + (servoDegOffset / SERVO_RANGE_DEG);
        return clampServoPos(pos);
    }

    /** Converts servo position -> turret degrees (0 = forward). */
    public static double servoPosToDeg(double servoPos) {
        return DIRECTION_SIGN * ((servoPos - FORWARD_POS) * SERVO_RANGE_DEG) / GEAR_RATIO;
    }

    public static double clampServoPos(double pos) {
        double lo = Range.clip(Math.min(MIN_POS, MAX_POS), 0.0, 1.0);
        double hi = Range.clip(Math.max(MIN_POS, MAX_POS), 0.0, 1.0);
        return Range.clip(pos, lo, hi);
    }

    private static double wrap180(double deg) {
        deg = deg % 360.0;
        if (deg > 180.0)  deg -= 360.0;
        if (deg < -180.0) deg += 360.0;
        return deg;
    }

    /** AlphaZ normalizeToRange adapted to your asymmetric [minAngleDeg, maxAngleDeg] stops. */
    public static double normalizeToRange(double degrees) {
        double minA = minAngleDeg();
        double maxA = maxAngleDeg();
        double d = wrap180(degrees);

        if (d >= minA && d <= maxA) return d;

        double alt = d > 0 ? d - 360.0 : d + 360.0;
        if (alt >= minA && alt <= maxA) return alt;

        // Target is inside the forbidden wire zone: pick whichever stop is closer
        double distMin = Math.abs(wrap180(d - minA));
        double distMax = Math.abs(wrap180(d - maxA));
        return distMin <= distMax ? minA : maxA;
    }

    /** AlphaZ shortestPathInRange: picks the closest valid angle without crossing the wire stop. */
    public static double shortestPathInRange(double currentDeg, double targetDeg) {
        double minA = minAngleDeg();
        double maxA = maxAngleDeg();
        double path1 = normalizeToRange(targetDeg);
        double path2 = path1 > 0 ? path1 - 360.0 : path1 + 360.0;

        boolean p1Valid = path1 >= minA && path1 <= maxA;
        boolean p2Valid = path2 >= minA && path2 <= maxA;

        if (p1Valid && !p2Valid) return path1;
        if (p2Valid && !p1Valid) return path2;
        if (p1Valid && p2Valid) {
            return Math.abs(path1 - currentDeg) <= Math.abs(path2 - currentDeg) ? path1 : path2;
        }
        return path1;
    }

    /** Set a desired turret angle in degrees (0 = straight forward, + = CCW/left). */
    public void setTargetAngle(double desiredDeg) {
        if (!Double.isFinite(desiredDeg)) return;
        targetDeg = shortestPathInRange(currentDeg, desiredDeg);
    }

    /** Aim at a field point (inches, CCW heading in radians) using odometry pose. */
    public void aimAtPoint(double robotX, double robotY, double robotHeadingRad,
                           double goalX, double goalY) {
        double c = Math.cos(robotHeadingRad);
        double s = Math.sin(robotHeadingRad);
        double pivotX = robotX + PIVOT_FORWARD_IN * c - PIVOT_LEFT_IN * s;
        double pivotY = robotY + PIVOT_FORWARD_IN * s + PIVOT_LEFT_IN * c;

        double fieldAngleRad = Math.atan2(goalY - pivotY, goalX - pivotX);
        double relativeDeg   = Math.toDegrees(fieldAngleRad - robotHeadingRad);
        setTargetAngle(relativeDeg);
    }

    /** Lock straight forward (0 deg = FORWARD_POS). */
    public void holdForward() {
        targetDeg = 0.0;
    }

    /** Manual D-pad jog in raw servo units (e.g. +/- 0.05), wire-clamped. */
    public void jogServoPos(double deltaPos) {
        double nextPos = clampServoPos(lastServoPos + deltaPos);
        currentDeg = servoPosToDeg(nextPos);
        targetDeg  = currentDeg;
        if (ready) writeServoPos(nextPos);
    }

    /** Call once every loop() to slew smoothly and keep both servos stiff. */
    public void update() {
        double dt = slewTimer.seconds();
        slewTimer.reset();
        if (!ready) {
            slewRateDegS = 0.0;
            return;
        }

        double prevDeg = currentDeg;
        if (MAX_SLEW_DEG_S <= 0 || dt <= 0 || dt > 0.25) {
            currentDeg = targetDeg;
            slewRateDegS = 0.0;
        } else {
            double err = targetDeg - currentDeg;
            double maxStep = MAX_SLEW_DEG_S * dt;
            currentDeg += Range.clip(err, -maxStep, maxStep);
            slewRateDegS = Math.abs(currentDeg - prevDeg) / dt;
        }

        double pos = degToServoPos(currentDeg);
        if (Math.abs(pos - lastServoPos) > 1e-4 || watchdogTimer.milliseconds() >= PWM_WATCHDOG_MS) {
            writeServoPos(pos);
        }
    }

    private static void enablePwm(Servo s) {
        if (s == null) return;
        try {
            s.getClass().getMethod("setPwmEnable").invoke(s);
        } catch (Exception ignored) {
            // Platform/shim does not expose setPwmEnable()
        }
    }

    private void writeServoPos(double pos) {
        pos = clampServoPos(pos);
        leftGearbox.setPosition(pos);
        rightGearbox.setPosition(pos);
        enablePwm(leftGearbox);
        enablePwm(rightGearbox);
        lastServoPos = pos;
        watchdogTimer.reset();
    }

    public double getCurrentAngleDeg() { return currentDeg; }
    public double getTargetAngleDeg()  { return targetDeg; }
    public double getServoPos()        { return lastServoPos; }

    public void addTelemetry(Telemetry telemetry) {
        if (!ready) {
            telemetry.addData("🟢 TURRET POS", "LOCKED - check gearboxl / gearboxr config");
            return;
        }
        telemetry.addData("🟢 TURRET POS",
                String.format(Locale.US, "pos=%.3f  cur=%.1f deg  tgt=%.1f deg  limits=[%.0f, %.0f]",
                        lastServoPos, currentDeg, targetDeg, minAngleDeg(), maxAngleDeg()));
    }
}
