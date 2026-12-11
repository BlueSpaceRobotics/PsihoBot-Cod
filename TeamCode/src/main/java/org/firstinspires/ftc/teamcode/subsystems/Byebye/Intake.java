package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import android.graphics.Color;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Intake {
    public enum State { IDLE, INTAKING, REVERSING, REJECTING, FEEDING, FULL }

    public enum Ball { NONE, POLLEN, OTHER }

    private final DcMotorEx motor;
    private final NormalizedColorSensor colorSensor;
    private final DistanceSensor distanceSensor;
    private final VoltageCompensator voltage;
    private final float[] hsv = new float[3];
    private final ElapsedTime rejectTimer = new ElapsedTime();

    private State state = State.IDLE;
    private Ball currentBall = Ball.NONE;
    private boolean ballWasPresent = false;
    private boolean rejecting = false;
    private boolean wantIntake = false;
    private boolean wantReverse = false;
    private boolean wantFeed = false;
    private int ballCount = 0;
    private double appliedPower = 0.0;

    public Intake(HardwareMap hardwareMap, VoltageCompensator voltage) {
        this.voltage = voltage;
        motor = hardwareMap.get(DcMotorEx.class, ByebyeConfig.INTAKE_MOTOR);
        motor.setDirection(ByebyeConfig.INTAKE_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        colorSensor = hardwareMap.tryGet(NormalizedColorSensor.class, ByebyeConfig.INTAKE_COLOR_SENSOR);
        if (colorSensor != null) {
            colorSensor.setGain(ByebyeConfig.COLOR_GAIN);
        }
        distanceSensor = colorSensor instanceof DistanceSensor ? (DistanceSensor) colorSensor : null;
    }

    public void toggle() {
        wantIntake = !wantIntake;
    }

    public void setIntaking(boolean on) {
        wantIntake = on;
    }

    public void setReversing(boolean on) {
        wantReverse = on;
    }

    public void setFeeding(boolean on) {
        wantFeed = on;
    }

    public void onBallLaunched() {
        if (ballCount > 0) ballCount--;
    }

    public void resetCount() {
        ballCount = 0;
    }

    public void setBallCount(int count) {
        ballCount = Math.max(0, Math.min(count, ByebyeConfig.MAX_BALLS));
    }

    public void update() {
        currentBall = readBall();
        boolean present = currentBall != Ball.NONE;

        if (present && !ballWasPresent && wantIntake && !wantFeed && !wantReverse) {
            if (currentBall == Ball.POLLEN && ballCount < ByebyeConfig.MAX_BALLS) {
                ballCount++;
            } else {
                rejecting = true;
                rejectTimer.reset();
            }
        }
        ballWasPresent = present;

        if (rejecting && rejectTimer.milliseconds() >= ByebyeConfig.REJECT_MS) {
            rejecting = false;
        }

        double power;
        if (wantFeed) {
            state = State.FEEDING;
            power = ByebyeConfig.INTAKE_FEED_POWER;
        } else if (wantReverse) {
            state = State.REVERSING;
            power = ByebyeConfig.INTAKE_REVERSE_POWER;
        } else if (rejecting) {
            state = State.REJECTING;
            power = ByebyeConfig.INTAKE_REVERSE_POWER;
        } else if (wantIntake && hasSensor() && ballCount >= ByebyeConfig.MAX_BALLS) {
            state = State.FULL;
            power = 0.0;
        } else if (wantIntake) {
            state = State.INTAKING;
            power = ByebyeConfig.INTAKE_POWER;
        } else {
            state = State.IDLE;
            power = 0.0;
        }

        appliedPower = voltage.scale(power);
        motor.setPower(appliedPower);
    }

    private Ball readBall() {
        if (colorSensor == null) return Ball.NONE;

        NormalizedRGBA colors = colorSensor.getNormalizedColors();
        boolean present;
        if (distanceSensor != null) {
            present = distanceSensor.getDistance(DistanceUnit.CM) <= ByebyeConfig.BALL_PRESENT_DISTANCE_CM;
        } else {
            present = colors.alpha >= ByebyeConfig.BALL_PRESENT_ALPHA;
        }
        if (!present) return Ball.NONE;

        Color.RGBToHSV(
                (int) (Math.min(colors.red, 1f) * 255),
                (int) (Math.min(colors.green, 1f) * 255),
                (int) (Math.min(colors.blue, 1f) * 255),
                hsv);

        boolean yellowHue = hsv[0] >= ByebyeConfig.POLLEN_HUE_MIN && hsv[0] <= ByebyeConfig.POLLEN_HUE_MAX;
        boolean saturated = hsv[1] >= ByebyeConfig.POLLEN_SATURATION_MIN;
        return yellowHue && saturated ? Ball.POLLEN : Ball.OTHER;
    }

    public boolean hasSensor() {
        return colorSensor != null;
    }

    public boolean hasBalls() {
        return !hasSensor() || ballCount > 0;
    }

    public State getState() {
        return state;
    }

    public Ball getCurrentBall() {
        return currentBall;
    }

    public int getBallCount() {
        return ballCount;
    }

    public boolean isIntaking() {
        return wantIntake;
    }

    public double getAppliedPower() {
        return appliedPower;
    }

    public float getHue() {
        return hsv[0];
    }

    public float getSaturation() {
        return hsv[1];
    }

    public void stop() {
        wantIntake = false;
        wantReverse = false;
        wantFeed = false;
        motor.setPower(0.0);
    }
}
