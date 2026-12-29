package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Turret {
    // ---- MEASURE / TUNE THESE ----
    // Servo travel from position 0 to 1. The servo does 355 deg over 500-2500 us, but the hub's
    // default range is 600-2400 us, so 0 to 1 gives 355 * 1800 / 2000 = 319.5 deg.
    static final double SERVO_RANGE_DEG = 319.5;
    static final double FORWARD_POS = 0.5;     // servo position where the turret points straight forward
    static final int DIRECTION = 1;            // 1: a bigger servo position turns the turret LEFT, -1: RIGHT
    static final double GEAR_RATIO = 0.99;     // servo degrees per turret degree
    static final double CABLE_RIGHT_DEG = -115; // the cable allows 120 right, minus 5 for safety
    static final double CABLE_LEFT_DEG = 175;   // the cable allows 180 left, minus 5 for safety
    static final double MIN_POS = 0.02, MAX_POS = 0.98; // servo ends
    static final double OFFSET_X = 0;          // turret center from tracking point: forward +, cm
    static final double OFFSET_Y = 0;          // left +, cm
    static final double LEAD_SEC = 0.0;        // raise slowly if the turret lags (0.05-0.15)
    static final double LEFT_TRIM = 0.0;       // small corrections if the servos fight
    static final double RIGHT_TRIM = 0.0;

    // Real limits: whichever comes first, the cable or the end of the servo travel.
    // With forward at 0.5 the servos can turn about the same amount to each side.
    static final double MIN_DEG = Math.max(CABLE_RIGHT_DEG, Math.min(posToDeg(MIN_POS), posToDeg(MAX_POS)));
    static final double MAX_DEG = Math.min(CABLE_LEFT_DEG, Math.max(posToDeg(MIN_POS), posToDeg(MAX_POS)));

    private final Servo left, right;
    private double lastDeg = 0;
    private double lastPos = Double.NaN;

    public Turret(HardwareMap hw) {
        left = hw.get(Servo.class, "gearboxl");
        right = hw.get(Servo.class, "gearboxr");

        // Both must stay FORWARD: reversing only one makes the servos fight each other.
        // If the turret turns the wrong way, change DIRECTION instead.
        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(Servo.Direction.FORWARD);
    }

    /** Aims at a field point using the odometry pose. Returns true if it is reachable. */
    public boolean aimAt(double goalX, double goalY, Odometry odo) {
        return aimAt(goalX, goalY, odo.x, odo.y, odo.heading, odo.omega);
    }

    /** Distances in cm, heading in radians, omega in rad/s. */
    public boolean aimAt(double goalX, double goalY,
                         double x, double y, double heading, double omega) {
        // Where the turret center is on the field
        double tx = x + OFFSET_X * Math.cos(heading) - OFFSET_Y * Math.sin(heading);
        double ty = y + OFFSET_X * Math.sin(heading) + OFFSET_Y * Math.cos(heading);

        // Angle to the goal, relative to the front of the robot
        double fieldAngle = Math.atan2(goalY - ty, goalX - tx);
        double predictedHeading = heading + omega * LEAD_SEC;
        double deg = wrap(Math.toDegrees(fieldAngle - predictedHeading));

        if (Double.isNaN(deg)) return false;   // bad Pinpoint reading: stay where we are

        boolean reachable = deg >= MIN_DEG && deg <= MAX_DEG;
        if (!reachable) {
            // Dead zone: wait at the limit closest to the last target
            deg = Math.abs(lastDeg - MIN_DEG) < Math.abs(lastDeg - MAX_DEG)
                    ? MIN_DEG : MAX_DEG;
        }

        setAngle(deg);
        return reachable;
    }

    /** 0 = robot forward, positive = left, negative = right. */
    public void setAngle(double deg) {
        deg = clamp(deg, MIN_DEG, MAX_DEG);
        lastDeg = deg;
        write(FORWARD_POS + DIRECTION * deg * GEAR_RATIO / SERVO_RANGE_DEG);
    }

    /** Points straight forward (FORWARD_POS). */
    public void goToStart() {
        setAngle(0);
    }

    private static double posToDeg(double pos) {
        return DIRECTION * (pos - FORWARD_POS) * SERVO_RANGE_DEG / GEAR_RATIO;
    }

    /** Only sends to the hub when the position changes (each write costs ~1-2 ms). */
    private void write(double pos) {
        if (pos == lastPos) return;
        left.setPosition(clamp(pos + LEFT_TRIM, 0, 1));
        right.setPosition(clamp(pos + RIGHT_TRIM, 0, 1));
        lastPos = pos;
    }

    /** Last commanded angle, not the measured one. */
    public double getTargetAngle() {
        return lastDeg;
    }

    private static double wrap(double deg) {
        deg %= 360;
        if (deg > 180) deg -= 360;
        if (deg < -180) deg += 360;
        return deg;
    }

    private static double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}