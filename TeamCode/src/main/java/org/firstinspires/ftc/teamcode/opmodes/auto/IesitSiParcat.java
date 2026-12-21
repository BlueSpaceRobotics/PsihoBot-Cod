package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@Autonomous(name = "IesitSiParcat")
public class IesitSiParcat extends LinearOpMode {
    private final DcMotor[] motors = new DcMotor[4];

    @Override
    public void runOpMode() {
        motors[0] = hardwareMap.dcMotor.get("front_left_motor");
        motors[1] = hardwareMap.dcMotor.get("front_right_motor");
        motors[2] = hardwareMap.dcMotor.get("back_left_motor");
        motors[3] = hardwareMap.dcMotor.get("back_right_motor");

        motors[0].setDirection(DcMotor.Direction.REVERSE);
        motors[1].setDirection(DcMotor.Direction.FORWARD);
        motors[2].setDirection(DcMotor.Direction.REVERSE);
        motors[3].setDirection(DcMotor.Direction.FORWARD);

        for (DcMotor m : motors) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        waitForStart();

        motors[0].setPower(0.5);
        motors[1].setPower(-0.5);
        motors[2].setPower(-0.5);
        motors[3].setPower(0.5);
        sleep(600);

        for (DcMotor m : motors) m.setPower(0);
    }
}