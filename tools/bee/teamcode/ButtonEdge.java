package org.firstinspires.ftc.teamcode.subsystems.Byebye;

public class ButtonEdge {
    private boolean previous = false;

    public boolean pressed(boolean current) {
        boolean result = current && !previous;
        previous = current;
        return result;
    }
}
