package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.qualcomm.robotcore.util.ElapsedTime;

public class DriveShaper {
    private final ElapsedTime timer = new ElapsedTime();
    private double forward = 0.0;
    private double strafe = 0.0;
    private double turn = 0.0;

    public static double shape(double value, double deadzone, double expo) {
        double magnitude = Math.abs(value);
        if (magnitude < deadzone) return 0.0;
        double scaled = Math.min((magnitude - deadzone) / (1.0 - deadzone), 1.0);
        double curved = (1.0 - expo) * scaled + expo * scaled * scaled * scaled;
        return Math.copySign(curved, value);
    }

    private static double slew(double current, double target, double accel, double decel, double dt) {
        boolean slowingDown = Math.abs(target) < Math.abs(current) || Math.signum(target) != Math.signum(current);
        double maxStep = (slowingDown ? decel : accel) * dt;
        double delta = target - current;
        if (Math.abs(delta) <= maxStep) return target;
        return current + Math.copySign(maxStep, delta);
    }

    public void update(double rawForward, double rawStrafe, double rawTurn, double speedScale) {
        double dt = Math.min(timer.seconds(), 0.1);
        timer.reset();

        double targetForward = shape(rawForward, ByebyeConfig.SHAPER_STICK_DEADZONE, ByebyeConfig.SHAPER_DRIVE_EXPO) * speedScale;
        double targetStrafe = shape(rawStrafe, ByebyeConfig.SHAPER_STICK_DEADZONE, ByebyeConfig.SHAPER_DRIVE_EXPO) * speedScale;
        double targetTurn = shape(rawTurn, ByebyeConfig.SHAPER_STICK_DEADZONE, ByebyeConfig.SHAPER_TURN_EXPO) * speedScale * ByebyeConfig.SHAPER_TURN_SCALE;

        forward = slew(forward, targetForward, ByebyeConfig.SHAPER_DRIVE_ACCEL, ByebyeConfig.SHAPER_DRIVE_DECEL, dt);
        strafe = slew(strafe, targetStrafe, ByebyeConfig.SHAPER_DRIVE_ACCEL, ByebyeConfig.SHAPER_DRIVE_DECEL, dt);
        turn = slew(turn, targetTurn, ByebyeConfig.SHAPER_TURN_ACCEL, ByebyeConfig.SHAPER_TURN_DECEL, dt);
    }

    public void reset() {
        forward = 0.0;
        strafe = 0.0;
        turn = 0.0;
        timer.reset();
    }

    public double getForward() {
        return forward;
    }

    public double getStrafe() {
        return strafe;
    }

    public double getTurn() {
        return turn;
    }
}
