package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class Launcher {
    public enum State { IDLE, SPIN_UP, READY, FEEDING, RECOVERING }

    private final DcMotorEx leftMotor;
    private final DcMotorEx rightMotor;
    private final Servo gate;
    private final Servo hood;
    private final VoltageCompensator voltage;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime atSpeedTimer = new ElapsedTime();

    private State state = State.IDLE;
    private boolean enabled = false;
    private boolean shotRequested = false;
    private boolean shotJustFired = false;
    private double targetRpm = ByebyeConfig.LAUNCHER_DEFAULT_RPM;
    private double hoodPosition = ByebyeConfig.HOOD_DEFAULT;
    private double currentRpm = 0.0;
    private double appliedPower = 0.0;
    private int shotsFired = 0;

    public Launcher(HardwareMap hardwareMap, VoltageCompensator voltage) {
        this.voltage = voltage;
        leftMotor = hardwareMap.get(DcMotorEx.class, ByebyeConfig.LAUNCHER_LEFT_MOTOR);
        rightMotor = hardwareMap.tryGet(DcMotorEx.class, ByebyeConfig.LAUNCHER_RIGHT_MOTOR);
        gate = hardwareMap.tryGet(Servo.class, ByebyeConfig.GATE_SERVO);
        hood = hardwareMap.tryGet(Servo.class, ByebyeConfig.HOOD_SERVO);

        setupMotor(leftMotor, ByebyeConfig.LAUNCHER_LEFT_REVERSED);
        if (rightMotor != null) setupMotor(rightMotor, ByebyeConfig.LAUNCHER_RIGHT_REVERSED);

        if (gate != null) gate.setPosition(ByebyeConfig.GATE_CLOSED);
        if (hood != null) hood.setPosition(hoodPosition);
    }

    private void setupMotor(DcMotorEx motor, boolean reversed) {
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void toggleEnabled() {
        setEnabled(!enabled);
    }

    public void setEnabled(boolean on) {
        enabled = on;
    }

    public void requestShot(boolean held) {
        shotRequested = held;
    }

    public void setTargetRpm(double rpm) {
        targetRpm = Range.clip(rpm, 0.0, ByebyeConfig.LAUNCHER_MAX_RPM);
    }

    public void adjustTargetRpm(double delta) {
        setTargetRpm(targetRpm + delta);
    }

    public void setHood(double position) {
        hoodPosition = Range.clip(position, ByebyeConfig.HOOD_MIN, ByebyeConfig.HOOD_MAX);
    }

    public void adjustHood(double delta) {
        setHood(hoodPosition + delta);
    }

    public void update() {
        currentRpm = measureRpm();
        double target = enabled ? targetRpm : 0.0;

        double power = 0.0;
        if (enabled && target > 0) {
            double feedforward = ByebyeConfig.LAUNCHER_KV * target + ByebyeConfig.LAUNCHER_KS;
            double feedback = ByebyeConfig.LAUNCHER_KP * (target - currentRpm);
            power = Range.clip(voltage.scale(feedforward) + feedback, 0.0, 1.0);
        }
        appliedPower = power;
        leftMotor.setPower(power);
        if (rightMotor != null) rightMotor.setPower(power);

        boolean atSpeed = enabled && Math.abs(target - currentRpm) <= ByebyeConfig.LAUNCHER_TOLERANCE_RPM;
        if (!atSpeed) atSpeedTimer.reset();
        boolean settled = atSpeed && atSpeedTimer.milliseconds() >= ByebyeConfig.LAUNCHER_SETTLE_MS;

        switch (state) {
            case IDLE:
                if (enabled) setState(State.SPIN_UP);
                break;
            case SPIN_UP:
            case RECOVERING:
                if (!enabled) setState(State.IDLE);
                else if (settled) setState(State.READY);
                break;
            case READY:
                if (!enabled) setState(State.IDLE);
                else if (!atSpeed) setState(State.SPIN_UP);
                else if (shotRequested) setState(State.FEEDING);
                break;
            case FEEDING:
                if (stateTimer.milliseconds() >= ByebyeConfig.FEED_MS) {
                    shotsFired++;
                    shotJustFired = true;
                    setState(enabled ? State.RECOVERING : State.IDLE);
                }
                break;
        }

        if (gate != null) gate.setPosition(state == State.FEEDING ? ByebyeConfig.GATE_OPEN : ByebyeConfig.GATE_CLOSED);
        if (hood != null) hood.setPosition(hoodPosition);
    }

    private void setState(State next) {
        state = next;
        stateTimer.reset();
    }

    private double measureRpm() {
        double ticksPerSecond = Math.abs(leftMotor.getVelocity());
        if (rightMotor != null) {
            ticksPerSecond = (ticksPerSecond + Math.abs(rightMotor.getVelocity())) / 2.0;
        }
        return ticksPerSecond * 60.0 / ByebyeConfig.LAUNCHER_TICKS_PER_REV;
    }

    public boolean consumeShotFired() {
        boolean fired = shotJustFired;
        shotJustFired = false;
        return fired;
    }

    public boolean isFeeding() {
        return state == State.FEEDING;
    }

    public boolean isReady() {
        return state == State.READY;
    }

    public boolean isEnabled() {
        return enabled;
    }

    public State getState() {
        return state;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getCurrentRpm() {
        return currentRpm;
    }

    public double getAppliedPower() {
        return appliedPower;
    }

    public double getHood() {
        return hoodPosition;
    }

    public int getShotsFired() {
        return shotsFired;
    }

    public boolean hasSecondMotor() {
        return rightMotor != null;
    }

    public void stop() {
        enabled = false;
        leftMotor.setPower(0.0);
        if (rightMotor != null) rightMotor.setPower(0.0);
        if (gate != null) gate.setPosition(ByebyeConfig.GATE_CLOSED);
        state = State.IDLE;
    }
}
