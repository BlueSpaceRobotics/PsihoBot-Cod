package org.firstinspires.ftc.teamcode.subsystems.Byebye;

/** Validate distance samples before accepting a ball. A stop requires a new driver toggle to retry. */
public final class IntakeMonitor {
    private int close;
    public boolean fault;

    public void reset() { close = 0; }

    public boolean stop(double mm, double threshold, int confirmations) {
        // A finite far reading can mean open space. Never count zero as a ball.
        fault = !Double.isFinite(mm) || mm <= 0 || !Double.isFinite(threshold)
                || threshold <= 0 || confirmations < 1;
        if (fault || mm >= threshold) {
            reset();
            return fault;
        }
        if (++close < confirmations) return false;
        reset();
        return true;
    }
}
