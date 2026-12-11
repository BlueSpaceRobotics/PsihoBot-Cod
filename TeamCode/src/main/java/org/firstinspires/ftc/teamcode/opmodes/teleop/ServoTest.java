package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Servo Test")

public class ServoTest extends OpMode {
    double position = 0.39;
    boolean lastDpadUp = false;
    boolean lastDpadDown = false;
    private Servo servoUnghi;
    @Override
    public void init(){
        servoUnghi = hardwareMap.servo.get("servo");
    }
    @Override
    public void loop(){
        servoUnghi.setPosition(position);
        if(gamepad1.dpad_up && !lastDpadUp)
            position = 0.7;
        if(gamepad1.dpad_down && !lastDpadDown)
            position = 0.2;
        lastDpadDown = gamepad1.dpad_down;
        lastDpadUp = gamepad1.dpad_up;
        telemetry.addData("Pozitie", position);
        telemetry.update();
    }
}
