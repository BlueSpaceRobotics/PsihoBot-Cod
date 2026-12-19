
package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.util.MotorWrapper;

@TeleOp(name = "!!TestIncrementMotor!!")
public class TestIncrementMotor extends LinearOpMode {

    MotorWrapper motor1;
    MotorWrapper motor2;
    MotorWrapper motor3;
    MotorWrapper motor4;

    private double power = 0;

    private boolean debounceSquare = false;
    private boolean debounceCircle = false;
    private boolean debounceCross = false;
    private boolean debounceLeftBumper = false;
    private boolean debounceRightBumper = true;

    private double velocityMotor1;
    private double velocityMotor2;
    private double velocityMotor3;
    private double velocityMotor4;

    public void initMotors() {
        motor1.init();
        motor2.init();
        motor3.init();
        motor4.init();
    }

    public void decrease() {
        if (!gamepad1.square && power > -1) {
            debounceSquare = false;
        } else {
            if (!debounceSquare) {
                power -= 0.1;
                debounceSquare = true;
            }
        }

        if (!gamepad1.left_bumper && power > -1) {
            debounceLeftBumper = false;
        } else {
            if (!debounceLeftBumper) {
                power = -1;
                debounceLeftBumper = true;
            }
        }
    }

    public void increase() {
        if (!gamepad1.circle && power < 1) {
            debounceCircle = false;
        } else {
            if (!debounceCircle) {
                power += 0.1;
                debounceCircle = true;
            }
        }

        if (!gamepad1.right_bumper && power < 1) {
            debounceRightBumper = false;
        } else {
            if (!debounceRightBumper) {
                power = 1;
                debounceRightBumper = true;
            }
        }
    }

    public void emergencyStop() {
        if (!gamepad1.cross) {
            debounceCross = false;
        } else {
            if (!debounceCross) {
                power = 0;
                debounceCross = true;
            }
        }
    }

    public void updateDrive() {
        motor1.setSpeed(power);
        motor2.setSpeed(power);
        motor3.setSpeed(power);
        motor4.setSpeed(power);

        increase();
        decrease();
        emergencyStop();

        velocityMotor1 = motor1.getVelocity();
        velocityMotor2 = motor2.getVelocity();
        velocityMotor3 = motor3.getVelocity();
        velocityMotor4 = motor4.getVelocity();

        telemetry.addData("power", power);
        telemetry.addData("velocity motor1", velocityMotor1);
        telemetry.addData("velocity motor2", velocityMotor2);
        telemetry.addData("velocity motor3", velocityMotor3);
        telemetry.addData("velocity motor4", velocityMotor4);
        telemetry.update();
    }

    @Override
    public void runOpMode() throws InterruptedException {

        motor1 = new MotorWrapper(hardwareMap.get(DcMotor.class, "motor1"));
        motor2 = new MotorWrapper(hardwareMap.get(DcMotor.class, "motor2"));
        motor3 = new MotorWrapper(hardwareMap.get(DcMotor.class, "motor3"));
        motor4 = new MotorWrapper(hardwareMap.get(DcMotor.class, "motor4"));

        waitForStart();

        if (opModeIsActive()) {
            initMotors();

            while (opModeIsActive()) {
                updateDrive();
            }
        }
    }
}

/*
How to use:
Square -> -0.1
Left bumper -> set directly to -1
Circle -> +0.1
Right bumper -> set directly to +1
Cross -> emergency stop
*/