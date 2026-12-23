package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

public class Odometry {
    // Centimeters from the robot's tracking point (tuned values from pedro/Constants, inches x 2.54)
    static final double X_POD_OFFSET = -16.37; // forward pod: left is +, right is -
    static final double Y_POD_OFFSET = 7.66;   // sideways pod: forward is +, backward is -

    private final GoBildaPinpointDriver pinpoint;

    public double x, y;     // cm
    public double heading;  // radians, left turn is +
    public double omega;    // rad/s

    public Odometry(HardwareMap hw) {
        pinpoint = hw.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(X_POD_OFFSET, Y_POD_OFFSET, DistanceUnit.CM);

        // Use goBILDA_SWINGARM_POD if you have swingarm pods
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        // First is the forward pod, second is the sideways pod.
        // Change to REVERSED if that axis counts the wrong way.
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
    }
    /** Tells the Pinpoint where the robot is on the field: cm and degrees. */
    public void setPose(double xCm, double yCm, double headingDeg) {
        pinpoint.setPosition(new Pose2D(DistanceUnit.CM, xCm, yCm,
                AngleUnit.DEGREES, headingDeg));
    }

    /** Robot must be still. Makes the current pose (0, 0, 0). */
    public void reset() {
        pinpoint.resetPosAndIMU();
    }

    /** READY = everything works. FAULT_... = a pod is not detected. */
    public String getStatus() {
        return String.valueOf(pinpoint.getDeviceStatus());
    }

    /** Raw pod counts: they must change when that pod's wheel turns. */
    public int getForwardPodTicks() { return pinpoint.getEncoderX(); }
    public int getSidewaysPodTicks() { return pinpoint.getEncoderY(); }

    /** Call once at the start of every loop. */
    public void update() {
        pinpoint.update();
        x = pinpoint.getPosX(DistanceUnit.CM);
        y = pinpoint.getPosY(DistanceUnit.CM);
        heading = pinpoint.getHeading(AngleUnit.RADIANS);
        omega = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
    }
}