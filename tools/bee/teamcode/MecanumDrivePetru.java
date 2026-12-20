package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class MecanumDrivePetru {
    // A new power is only sent to a motor if it differs from the last one by more than this.
    // Skips useless hub writes (~1-2 ms each) when the sticks are still or barely move.
    private static final double POWER_EPS = 0.005;

    // Index order everywhere: FL, FR, BL, BR
    private final DcMotor[] motors = new DcMotor[4];
    private final double[] lastPowers = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    public void init(HardwareMap hardwareMap) {
        motors[0] = hardwareMap.dcMotor.get("front_left_drive");
        motors[1] = hardwareMap.dcMotor.get("front_right_drive");
        motors[2] = hardwareMap.dcMotor.get("back_left_drive");
        motors[3] = hardwareMap.dcMotor.get("back_right_drive");

        motors[0].setDirection(DcMotor.Direction.REVERSE);
        motors[1].setDirection(DcMotor.Direction.FORWARD);
        motors[2].setDirection(DcMotor.Direction.REVERSE);
        motors[3].setDirection(DcMotor.Direction.FORWARD);

        for (DcMotor m : motors) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    public void drive(double forward, double right, double rotate) {
        double fl = forward + right + rotate;
        double fr = forward - right - rotate;
        double bl = forward - right + rotate;
        double br = forward + right - rotate;

        // Scale everything down together if any wheel would go above 1.0,
        // so the robot keeps moving in the direction you asked for.
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));

        setPower(0, fl / max);
        setPower(1, fr / max);
        setPower(2, bl / max);
        setPower(3, br / max);
    }

    public void stop() {
        drive(0, 0, 0);
    }

    /**
     * Last powers sent to the motors (FL, FR, BL, BR).
     * Comes from memory: motor.getPower() would ask the hub = 4 extra slow reads per loop.
     * Don't modify the returned array.
     */
    public double[] getPowers() {
        return lastPowers;
    }

    private void setPower(int i, double power) {
        double last = lastPowers[i];
        boolean mustStop = power == 0 && last != 0;   // an exact 0 always goes through
        if (Double.isNaN(last) || mustStop || Math.abs(power - last) > POWER_EPS) {
            motors[i].setPower(power);
            lastPowers[i] = power;
        }
    }
}
