package org.firstinspires.ftc.teamcode.subsystems.Byebye;

/** Pinpoint inches, CCW positive. A positive turret angle points left. */
public final class BasketAim {
    private double targetX, targetY;
    private boolean referenced;
    private boolean fieldMode;
    private long previousMs;
    public double bearing = Double.NaN, range = Double.NaN, command, slewRateDegS;
    public String status = "Set reference during INIT";

    public void start(boolean ready, double x, double y, double heading, double forward, double left) {
        start(ready, x, y, heading, 0.0, forward, left);
    }

    public void start(boolean ready, double x, double y, double heading,
                      double turretZeroOffsetDeg, double forward, double left) {
        fieldMode = false;
        double aimHeading = heading + Math.toRadians(turretZeroOffsetDeg);
        double c = Math.cos(aimHeading), s = Math.sin(aimHeading);
        targetX = x + forward * c - left * s;
        targetY = y + forward * s + left * c;
        referenced = ready && Double.isFinite(targetX) && Double.isFinite(targetY)
                && Math.hypot(forward, left) >= 1;
        status = referenced ? "Referenced" : "Hold - repeat INIT";
    }

    public void startField(boolean ready, double goalX, double goalY) {
        fieldMode = true;
        targetX = goalX;
        targetY = goalY;
        referenced = ready && Double.isFinite(goalX) && Double.isFinite(goalY);
        status = referenced ? "Referenced (field)" : "Hold - wait for pose";
    }

    public void recoverFieldReference(boolean ready) {
        if (fieldMode && ready && Double.isFinite(targetX) && Double.isFinite(targetY)) {
            referenced = true;
            status = "Referenced (field)";
        }
    }

    public void reanchorTarget(double oldX, double oldY, double oldHeading,
                               double newX, double newY, double newHeading) {
        if (!referenced || fieldMode) return;
        if (!Double.isFinite(oldX) || !Double.isFinite(oldY) || !Double.isFinite(oldHeading)
                || !Double.isFinite(newX) || !Double.isFinite(newY) || !Double.isFinite(newHeading)) {
            return;
        }
        double dx = targetX - oldX, dy = targetY - oldY;
        double co = Math.cos(oldHeading), so = Math.sin(oldHeading);
        double localF = dx * co + dy * so;
        double localL = -dx * so + dy * co;
        double cn = Math.cos(newHeading), sn = Math.sin(newHeading);
        targetX = newX + localF * cn - localL * sn;
        targetY = newY + localF * sn + localL * cn;
    }

    public boolean isReferenced() { return referenced; }
    public boolean isFieldMode() { return fieldMode; }
    public double getTargetX() { return targetX; }
    public double getTargetY() { return targetY; }

    public boolean update(long nowMs, boolean ready, double x, double y, double heading,
                          boolean paused, double limit, double rate) {
        return update(nowMs, ready, x, y, heading, 0.0, 0.0, 0.0, paused, limit, rate);
    }

    public boolean update(long nowMs, boolean ready, double x, double y, double heading,
                          double pivotForwardIn, double pivotLeftIn,
                          boolean paused, double limit, double rate) {
        return update(nowMs, ready, x, y, heading, pivotForwardIn, pivotLeftIn, 0.0, paused, limit, rate);
    }

    public boolean update(long nowMs, boolean ready, double x, double y, double heading,
                          double pivotForwardIn, double pivotLeftIn, double turretZeroOffsetDeg,
                          boolean paused, double limit, double rate) {
        long dt = nowMs - previousMs;
        previousMs = nowMs;
        bearing = range = Double.NaN;
        slewRateDegS = 0.0;
        if (!ready || !Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) {
            referenced = false; // a device reset can change the origin
            status = "Pinpoint fault - repeat INIT";
            return false;
        }
        if (!referenced) {
            status = fieldMode ? "No reference - wait for pose" : "No reference - repeat INIT";
            return false;
        }
        double c = Math.cos(heading), s = Math.sin(heading);
        double px = x + pivotForwardIn * c - pivotLeftIn * s;
        double py = y + pivotForwardIn * s + pivotLeftIn * c;
        double dx = targetX - px, dy = targetY - py;
        range = Math.hypot(dx, dy);
        if (!Double.isFinite(range) || range < 1) { status = "Hold - too close"; return false; }
        double delta = Math.atan2(dy, dx) - (heading + Math.toRadians(turretZeroOffsetDeg));
        bearing = Math.toDegrees(Math.atan2(Math.sin(delta), Math.cos(delta)));
        if (!(limit > 0 && limit <= 180 && rate > 0 && Double.isFinite(rate))) {
            status = "Hold - invalid limits";
            return false;
        }
        if (paused) { status = "Hold - paused"; return false; }
        if (limit < 175.0 && Math.abs(bearing) > 150.0) { status = "Hold - behind robot"; return false; }
        if (dt <= 0 || dt > 100) { status = "Hold - timing"; return false; }
        double clamped = Math.max(-limit, Math.min(limit, bearing));
        double goal = Math.abs(bearing) < 0.5 ? 0 : clamped;
        double err = goal - command;
        double maxStep = rate * dt / 1000.0;
        double pStep = Math.abs(err) * Math.min(1.0, 8.0 * dt / 1000.0);
        double step = Math.min(maxStep, Math.max(Math.min(Math.abs(err), 0.15), pStep));
        double deltaCmd = Math.copySign(Math.min(Math.abs(err), step), err);
        command += deltaCmd;
        slewRateDegS = Math.abs(deltaCmd) * 1000.0 / dt;
        status = Math.abs(bearing) > limit ? "Clamped at limit" : "Tracking";
        return true;
    }

    // Measured positions in physical left, straight, right order for each servo.
    public double output(double[] poses, double limit) {
        double fraction = Math.min(1, Math.abs(command) / limit);
        return poses[1] + fraction * (poses[command > 0 ? 0 : 2] - poses[1]);
    }
}
