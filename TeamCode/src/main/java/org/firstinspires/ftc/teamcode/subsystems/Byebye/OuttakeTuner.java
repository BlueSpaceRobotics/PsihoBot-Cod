package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.List;

/**
 * Flywheel tuning workflow (stand clear of the flywheel, it WILL spin up):
 *
 *  1. A  = auto-characterize: sweeps power 30%..100%, fits  power = kS + kV * rpm.
 *     Y  = apply the measured kV/kS to the controller.
 *  2. X  = step test at the test RPM: reports rise time, overshoot, settling time, steady error.
 *     Back/Share = hold the test RPM continuously (watch Target vs Actual, tap a shot-feed to see recovery).
 *  3. D-pad left/right = pick a gain, D-pad up/down = +10% / -10%. Repeat step 2.
 *     Order that works: kV (from step 1) -> kP until fast without oscillating -> kD only if it rings -> kI last, tiny.
 *  4. Bumpers change the test RPM by 100.  B = stop everything.
 *
 * When happy, copy the printed gains into FlywheelController.DEFAULT_*.
 */
@TeleOp(name = "Byebye Outtake Tuner", group = "Byebye")
public class OuttakeTuner extends OpMode {

    private enum Mode { IDLE, CHARACTERIZE, STEP, HOLD }

    private static final double[] CHAR_POWERS = {0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00};
    private static final double CHAR_STEP_MS = 2500;
    private static final double CHAR_WINDOW_MS = 800;     // average the last part of each step
    private static final double STEP_DURATION_MS = 4000;
    private static final String[] PARAM_NAMES = {"kP", "kI", "kD", "kV", "kS"};
    private static final double[] PARAM_SEEDS = {1e-4, 1e-6, 1e-5, 1e-4, 0.01};

    private static class ButtonEdge {
        private boolean last = false;
        boolean pressed(boolean now) {
            boolean r = now && !last;
            last = now;
            return r;
        }
    }

    private final ButtonEdge aBtn = new ButtonEdge(), bBtn = new ButtonEdge(), xBtn = new ButtonEdge();
    private final ButtonEdge yBtn = new ButtonEdge(), backBtn = new ButtonEdge();
    private final ButtonEdge lbBtn = new ButtonEdge(), rbBtn = new ButtonEdge();
    private final ButtonEdge dLeft = new ButtonEdge(), dRight = new ButtonEdge();
    private final ButtonEdge dUp = new ButtonEdge(), dDown = new ButtonEdge();

    private List<LynxModule> hubs;
    private FlywheelController fly;
    private VoltageSensor battery;
    private double voltage = 12.0;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime modeTimer = new ElapsedTime();

    private Mode mode = Mode.IDLE;
    private double testRpm = 3000;
    private int paramIndex = 0;

    // Characterization
    private int charIndex = 0;
    private double sumRpm = 0;
    private int sumCount = 0;
    private final List<Double> charRpm = new ArrayList<>();
    private final List<Double> charPower = new ArrayList<>();
    private boolean charValid = false;
    private double charKv = 0, charKs = 0;

    // Step response
    private final List<double[]> stepSamples = new ArrayList<>();
    private boolean stepDone = false;
    private double riseMs = Double.NaN, overshootPct = 0, settleMs = 0, steadyErrRpm = 0;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        telemetry.setMsTransmissionInterval(100);
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, ByebyeConfig.OUTTAKE_MOTOR);
        fly = new FlywheelController(motor);
        battery = hardwareMap.voltageSensor.iterator().next();
        voltage = Math.max(battery.getVoltage(), ByebyeConfig.MIN_VOLTAGE_FOR_COMP);
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        if (voltageTimer.milliseconds() > 200) {
            voltage = Math.max(battery.getVoltage(), ByebyeConfig.MIN_VOLTAGE_FOR_COMP);
            voltageTimer.reset();
        }

        handleInput();

        switch (mode) {
            case CHARACTERIZE: runCharacterization(); break;
            case STEP:         runStep(); break;
            case HOLD:         fly.setTargetRpm(testRpm); break;
            default:           fly.setTargetRpm(0); break;
        }
        fly.update(voltage);

        sendTelemetry();
    }

    @Override
    public void stop() {
        fly.stop();
    }

    // ---------------------------------------------------------------- input

    private void handleInput() {
        if (bBtn.pressed(gamepad1.b)) {
            mode = Mode.IDLE;
            fly.setTargetRpm(0);
        }
        if (aBtn.pressed(gamepad1.a) && mode == Mode.IDLE) startCharacterization();
        if (xBtn.pressed(gamepad1.x) && mode == Mode.IDLE) startStep();
        if (backBtn.pressed(gamepad1.back)) {
            if (mode == Mode.HOLD) {
                mode = Mode.IDLE;
            } else if (mode == Mode.IDLE) {
                fly.resetController();
                mode = Mode.HOLD;
            }
        }
        if (yBtn.pressed(gamepad1.y) && charValid) {
            fly.kV = charKv;
            fly.kS = Math.max(0, charKs);
        }

        if (rbBtn.pressed(gamepad1.right_bumper)) testRpm += 100;
        if (lbBtn.pressed(gamepad1.left_bumper)) testRpm = Math.max(0, testRpm - 100);

        if (dRight.pressed(gamepad1.dpad_right)) paramIndex = (paramIndex + 1) % PARAM_NAMES.length;
        if (dLeft.pressed(gamepad1.dpad_left)) paramIndex = (paramIndex + PARAM_NAMES.length - 1) % PARAM_NAMES.length;
        if (dUp.pressed(gamepad1.dpad_up)) adjustParam(1.10);
        if (dDown.pressed(gamepad1.dpad_down)) adjustParam(0.90);
    }

    private double getParam(int i) {
        switch (i) {
            case 0: return fly.getPid().kP;
            case 1: return fly.getPid().kI;
            case 2: return fly.getPid().kD;
            case 3: return fly.kV;
            default: return fly.kS;
        }
    }

    private void setParam(int i, double v) {
        switch (i) {
            case 0: fly.getPid().kP = v; break;
            case 1: fly.getPid().kI = v; break;
            case 2: fly.getPid().kD = v; break;
            case 3: fly.kV = v; break;
            default: fly.kS = v; break;
        }
    }

    private void adjustParam(double factor) {
        double v = getParam(paramIndex);
        // A gain of exactly 0 can't be scaled, so start it from a sensible seed
        if (v == 0) {
            if (factor > 1.0) setParam(paramIndex, PARAM_SEEDS[paramIndex]);
        } else {
            setParam(paramIndex, v * factor);
        }
    }

    // ---------------------------------------------------------------- characterization

    private void startCharacterization() {
        charIndex = 0;
        sumRpm = 0;
        sumCount = 0;
        charRpm.clear();
        charPower.clear();
        charValid = false;
        modeTimer.reset();
        mode = Mode.CHARACTERIZE;
    }

    private void runCharacterization() {
        double elapsed = modeTimer.milliseconds();
        double p = CHAR_POWERS[charIndex];
        fly.setOpenLoop(p);

        if (elapsed > CHAR_STEP_MS - CHAR_WINDOW_MS) {
            sumRpm += fly.getMeasuredRpm();
            sumCount++;
        }
        if (elapsed >= CHAR_STEP_MS) {
            if (sumCount > 0) {
                charRpm.add(sumRpm / sumCount);
                // Normalise to 12V so the result matches how the controller scales feed-forward
                charPower.add(p * FlywheelController.REFERENCE_VOLTAGE / voltage);
            }
            sumRpm = 0;
            sumCount = 0;
            charIndex++;
            modeTimer.reset();
            if (charIndex >= CHAR_POWERS.length) {
                finishCharacterization();
            }
        }
    }

    /** Least squares fit of  power = kS + kV * rpm. */
    private void finishCharacterization() {
        fly.setTargetRpm(0);          // also clears the open-loop override
        mode = Mode.IDLE;
        int n = charRpm.size();
        if (n < 3) return;
        double mx = 0, my = 0;
        for (int i = 0; i < n; i++) {
            mx += charRpm.get(i);
            my += charPower.get(i);
        }
        mx /= n;
        my /= n;
        double sxx = 0, sxy = 0;
        for (int i = 0; i < n; i++) {
            double dx = charRpm.get(i) - mx;
            sxx += dx * dx;
            sxy += dx * (charPower.get(i) - my);
        }
        if (sxx < 1e-6) return;
        charKv = sxy / sxx;
        charKs = my - charKv * mx;
        charValid = charKv > 0;
    }

    // ---------------------------------------------------------------- step response

    private void startStep() {
        stepSamples.clear();
        stepDone = false;
        fly.resetController();
        modeTimer.reset();
        mode = Mode.STEP;
    }

    private void runStep() {
        double t = modeTimer.milliseconds();
        fly.setTargetRpm(testRpm);
        stepSamples.add(new double[]{t, fly.getMeasuredRpm()});
        if (t >= STEP_DURATION_MS) {
            computeStepMetrics();
            fly.setTargetRpm(0);
            mode = Mode.IDLE;
            stepDone = true;
        }
    }

    private void computeStepMetrics() {
        double target = testRpm;
        if (target <= 0 || stepSamples.isEmpty()) return;
        double t10 = -1, t90 = -1, peak = 0, lastOutside = 0;
        for (double[] s : stepSamples) {
            double t = s[0], v = s[1];
            if (t10 < 0 && v >= 0.10 * target) t10 = t;
            if (t90 < 0 && v >= 0.90 * target) t90 = t;
            if (v > peak) peak = v;
            if (Math.abs(v - target) > 0.03 * target) lastOutside = t;
        }
        riseMs = (t10 >= 0 && t90 >= 0) ? t90 - t10 : Double.NaN;
        overshootPct = Math.max(0, (peak - target) / target * 100.0);
        settleMs = lastOutside;

        double sum = 0;
        int count = 0;
        double tEnd = stepSamples.get(stepSamples.size() - 1)[0];
        for (double[] s : stepSamples) {
            if (s[0] >= tEnd - 500) {
                sum += s[1];
                count++;
            }
        }
        steadyErrRpm = count > 0 ? target - sum / count : 0;
    }

    // ---------------------------------------------------------------- telemetry

    private void sendTelemetry() {
        telemetry.addData("Mode", mode);
        telemetry.addData("Test RPM (bumpers +/-100)", "%.0f", testRpm);
        telemetry.addData("Target / Actual RPM", "%.0f / %.0f", fly.getTargetRpm(), fly.getMeasuredRpm());
        telemetry.addData("Error RPM", "%.0f", fly.getTargetRpm() - fly.getMeasuredRpm());
        telemetry.addData("Power / Battery", "%.2f / %.2fV", fly.getPower(), voltage);
        telemetry.addData("At speed", fly.isAtSpeed());
        if (fly.hasEncoderFault()) telemetry.addLine("!! ENCODER FAULT: unplugged or reversed, running open-loop !!");

        telemetry.addLine("---- Gains (D-pad L/R select, U/D = +/-10%) ----");
        for (int i = 0; i < PARAM_NAMES.length; i++) {
            telemetry.addData((i == paramIndex ? "> " : "  ") + PARAM_NAMES[i], "%.7f", getParam(i));
        }

        if (mode == Mode.CHARACTERIZE) {
            telemetry.addData("Characterizing", "step %d / %d  (B aborts)", charIndex + 1, CHAR_POWERS.length);
        }
        if (charValid) {
            telemetry.addData("Measured kV / kS", "%.7f / %.4f   (Y = apply)", charKv, charKs);
        }
        if (stepDone) {
            telemetry.addData("Step: rise 10-90% (ms)", "%.0f", riseMs);
            telemetry.addData("Step: overshoot (%)", "%.1f", overshootPct);
            telemetry.addData("Step: settle within 3% (ms)", "%.0f", settleMs);
            telemetry.addData("Step: steady-state error (rpm)", "%.1f", steadyErrRpm);
        }
        telemetry.addLine("A=characterize  X=step test  Back=hold  B=stop");
        telemetry.update();
    }
}
