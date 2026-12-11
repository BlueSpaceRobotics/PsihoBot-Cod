package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.pedropathing.math.Pose;

public class FieldView {
    private static final double ROBOT_RADIUS = 9.0;
    private static final double TARGET_RADIUS = 4.0;

    private final FieldManager field = PanelsField.INSTANCE.getField();
    private final Style robotStyle = new Style("", "#3F51B5", 0.75);
    private final Style aimStyle = new Style("", "#4CAF50", 0.75);
    private final Style targetStyle = new Style("", "#FFC107", 0.75);

    public FieldView() {
        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
    }

    public void draw(Pose pose) {
        field.setStyle(robotStyle);
        field.moveCursor(pose.x(), pose.y());
        field.circle(ROBOT_RADIUS);

        double noseX = pose.x() + ROBOT_RADIUS * Math.cos(pose.heading());
        double noseY = pose.y() + ROBOT_RADIUS * Math.sin(pose.heading());
        field.moveCursor(pose.x(), pose.y());
        field.line(noseX, noseY);

        field.update();
    }

    public void draw(Pose pose, double targetX, double targetY, boolean aiming) {
        field.setStyle(targetStyle);
        field.moveCursor(targetX, targetY);
        field.circle(TARGET_RADIUS);

        if (aiming) {
            field.setStyle(aimStyle);
            field.moveCursor(pose.x(), pose.y());
            field.line(targetX, targetY);
        }

        field.setStyle(robotStyle);
        field.moveCursor(pose.x(), pose.y());
        field.circle(ROBOT_RADIUS);

        double noseX = pose.x() + ROBOT_RADIUS * Math.cos(pose.heading());
        double noseY = pose.y() + ROBOT_RADIUS * Math.sin(pose.heading());
        field.moveCursor(pose.x(), pose.y());
        field.line(noseX, noseY);

        field.update();
    }
}
