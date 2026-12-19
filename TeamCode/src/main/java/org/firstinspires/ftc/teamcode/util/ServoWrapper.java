package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.Servo;

public class ServoWrapper {
    public Servo baseServo;

    public ServoWrapper(Servo baseServo) {
        this.baseServo = baseServo;
    }
    public void forward() {
        this.baseServo.setDirection(Servo.Direction.FORWARD);
    }
    public void reverse() {
        this.baseServo.setDirection(Servo.Direction.REVERSE);
    }
    public double getPosition() {
        return baseServo.getPosition();
    }
    public void setPosition(double position) {
        baseServo.setPosition(position);
    }
    public void scaleRange(double min, double max) {
        baseServo.scaleRange(min, max);
    }
    public void servoMap(double amount, double servoLimit) {
        this.setPosition(amount / servoLimit);
    }
}
