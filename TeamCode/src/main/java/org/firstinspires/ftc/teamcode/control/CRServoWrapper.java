package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.hardware.CRServo;

public class CRServoWrapper {
    public CRServo baseServo;

    public CRServoWrapper(CRServo baseServo) {
        this.baseServo = baseServo;
    }
    public void forward() {
        this.baseServo.setDirection(CRServo.Direction.FORWARD);
    }
    public void reverse() {
        this.baseServo.setDirection(CRServo.Direction.REVERSE);
    }
    public int getDirection() {
        if (this.baseServo.getDirection() == CRServo.Direction.FORWARD) {
            return 1;
        } else {
            return -1;
        }
    }
    public void setPower(double power) {
        this.baseServo.setPower(power);
    }
    public void set(double power) {
        if (power > 0) {
            this.forward();
        } else {
            this.reverse();
        }
        this.setPower(Math.abs(power));
    }
}
