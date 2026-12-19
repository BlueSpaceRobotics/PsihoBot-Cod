package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.DcMotor;

public class MotorWrapper {
    private final DcMotor baseMotor;
    private int lastNormalizedPosition;
    private long lastVelocityTime;
    private double lastSpeed;

    public MotorWrapper(DcMotor baseMotor) {
        this.baseMotor = baseMotor;
    }
    public void setBrake() {
        this.baseMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setFloat() {
        this.baseMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void forward() { this.baseMotor.setDirection(DcMotor.Direction.FORWARD);
    }

    public void reverse() {
        this.baseMotor.setDirection(DcMotor.Direction.REVERSE);
    }

    public void resetEncoder() {
        this.baseMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    }

    public void noEncoder() {
        this.baseMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public DcMotor getBaseMotor() {
        return baseMotor;
    }

    public DcMotor.Direction getDirection() {
        return baseMotor.getDirection();
    }
    public int getSignedDirection() {
        return getDirection() == DcMotor.Direction.FORWARD ? 1 : -1;
    }
    public int getPosition() {
        return baseMotor.getCurrentPosition();
    }
    public int getNormalizedPosition() {
        return getPosition() * getSignedDirection();
    }

    public int getNormalizedPositionDelta() {
        int currentNormalizedPosition = getNormalizedPosition();
        int delta = currentNormalizedPosition - lastNormalizedPosition;
        lastNormalizedPosition = currentNormalizedPosition;
        return delta;
    }

    public double getVelocity() {
        long now = System.nanoTime();
        double dt = (now - lastVelocityTime) / 1e9;
        lastVelocityTime = now;
        int deltaTicks = getNormalizedPositionDelta();
        return dt > 0 ? deltaTicks / dt : 0.0;
    }
    public void setSpeed(double speed) {
        if (speed == lastSpeed) return;
        baseMotor.setPower(speed);
        lastSpeed = speed;
    }

    public void init() {
        forward();
        resetEncoder();
        noEncoder();
        setFloat();
        baseMotor.setPower(0);
        lastSpeed = 0;
        lastNormalizedPosition = 0;
        lastVelocityTime = System.nanoTime();
    }
}
