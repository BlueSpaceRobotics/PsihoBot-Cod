package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import java.util.Arrays;

@TeleOp(name = "Byebye Gearbox Calibration", group = "Byebye")
public class GearboxCalibration extends OpMode {
    private ServoImplEx left, right;
    private double[] l, r;
    private int mode; // 1 left, 2 right, 3 paired
    private boolean armed, ended, neutral, lastA, lastJog;
    private int step;
    private long lastMove;
    private final double[] marks = {Double.NaN, Double.NaN, Double.NaN};

    @Override public void init() {
        left = hardwareMap.tryGet(ServoImplEx.class, ByebyeConfig.LEFT_GEARBOX);
        right = hardwareMap.tryGet(ServoImplEx.class, ByebyeConfig.RIGHT_GEARBOX);
        off();
        if (left == null || right == null || left == right ||
                left.getPortNumber() != 2 || right.getPortNumber() != 0 ||
                left.getController() == right.getController()) {
            ended = true;
            telemetry.log().add("LOCKED: verify gearboxl Expansion 2 and gearboxr Control 0");
            return;
        }
        l = copy(ByebyeConfig.LEFT_POSES);
        r = copy(ByebyeConfig.RIGHT_POSES);
        telemetry.log().add("Check physical ports. Single mode requires opposite gear disengaged.");
        telemetry.log().add("L " + left.getConnectionInfo());
        telemetry.log().add("R " + right.getConnectionInfo());
    }

    private static double[] copy(double[] a) {
        return a == null ? new double[0] : a.clone();
    }

    private void off() {
        try {
            if (left != null) left.setPwmDisable();
        } finally {
            if (right != null) right.setPwmDisable();
        }
    }

    @Override public void stop() { off(); }

    @Override public void loop() {
        boolean hold = gamepad1.left_bumper && gamepad1.right_bumper;
        boolean jog = gamepad1.dpad_left || gamepad1.dpad_right;
        long now = System.nanoTime();
        if (!ended && (gamepad1.b || (armed && !hold))) {
            ended = true;
            off();
        }
        if (!ended && !armed) {
            if (!gamepad1.left_bumper && !gamepad1.right_bumper && !gamepad1.a && !jog) {
                neutral = true;
                if (gamepad1.x) mode = 1;
                else if (gamepad1.y) mode = 2;
                else if (gamepad1.dpad_up) mode = 3;
            }
            boolean allowed = mode == 1 || mode == 2 ||
                    (mode == 3 && GearboxSteps.valid(l) && GearboxSteps.valid(r));
            if (allowed && neutral && hold && gamepad1.a && !lastA && !jog
                    && !gamepad1.x && !gamepad1.y && !gamepad1.dpad_up) {
                armed = true;
                move();
                lastMove = now;
            }
        } else if (armed && !ended) {
            if (jog && !lastJog && gamepad1.dpad_left != gamepad1.dpad_right
                    && now - lastMove >= 300000000L) {
                step = GearboxSteps.next(step, gamepad1.dpad_right);
                move();
                lastMove = now;
            }
            if (mode != 3 && !jog && now - lastMove >= 300000000L) {
                if (gamepad1.x) marks[0] = GearboxSteps.single(step);
                else if (gamepad1.y) marks[2] = GearboxSteps.single(step);
                else if (gamepad1.dpad_down) marks[1] = GearboxSteps.single(step);
            }
        }
        lastA = gamepad1.a;
        lastJog = jog;
        telemetry.addData("Mode", new String[]{"Select","LEFT only","RIGHT only","PAIR"}[mode]);
        telemetry.addData("State", ended ? "OFF - restart required" : armed ? "ARMED - release L1 or R1 to end" : "PWM OFF");
        if (!armed && !ended) {
            telemetry.addLine("Square left / Triangle right / Up pair. Hold L1+R1 + tap Cross");
            telemetry.addLine(mode == 3 ? (GearboxSteps.valid(l) && GearboxSteps.valid(r)
                    ? "Pair starts at measured centers" : "PAIR LOCKED: missing calibration")
                    : "First command 0.500! Disengage gears before first test.");
        }
        if (armed) {
            telemetry.addLine("Tap D-pad left/right to step. Circle ends.");
            if (mode == 3) telemetry.addData("Pair L/R", "%.4f / %.4f", GearboxSteps.pair(l,step), GearboxSteps.pair(r,step));
            else {
                telemetry.addData("Last command", "%.3f", GearboxSteps.single(step));
                telemetry.addLine("Record Square left / Down center / Triangle right");
                telemetry.addData("L / center / R", Arrays.toString(marks));
            }
        }
    }

    private void move() {
        try {
            if (mode == 3) {
                left.setPosition(GearboxSteps.pair(l,step));
                right.setPosition(GearboxSteps.pair(r,step));
                left.setPwmEnable();
                right.setPwmEnable();
            } else {
                ServoImplEx selected = mode == 1 ? left : right;
                selected.setPosition(GearboxSteps.single(step));
                selected.setPwmEnable();
            }
        } catch (RuntimeException error) {
            ended = true;
            off();
            throw error;
        }
    }
}

