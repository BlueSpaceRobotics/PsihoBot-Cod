package org.firstinspires.ftc.teamcode.utils;

public class LoopTimer {
    private long lastTime = 0;
    private double loopHz = 0;

    public void update() {
        long now = System.nanoTime();
        if (lastTime != 0) {
            double deltaSeconds = (now - lastTime) / 1e9;
            loopHz = 1.0 / deltaSeconds;
        }
        lastTime = now;
    }

    public double getHz() {
        return loopHz;
    }

    public void reset() {
        lastTime = 0;
        loopHz = 0;
    }
}