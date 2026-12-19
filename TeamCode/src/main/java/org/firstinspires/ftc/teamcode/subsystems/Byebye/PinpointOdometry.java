package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

public class PinpointOdometry {
    static final String DEVICE_NAME = "pinpoint";
    static final double X_POD_OFFSET_IN = -6.155960203155757;
    static final double Y_POD_OFFSET_IN = 6.216929278035803;

    private final GoBildaPinpointDriver pinpoint;
    private final boolean active;
    private double x = 0, y = 0, heading = 0;

    public PinpointOdometry(HardwareMap hw) {
        pinpoint = hw.tryGet(GoBildaPinpointDriver.class, DEVICE_NAME);
        active = pinpoint != null;
        if (active) {
            pinpoint.setOffsets(X_POD_OFFSET_IN, Y_POD_OFFSET_IN, DistanceUnit.INCH);
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.FORWARD);
            pinpoint.resetPosAndIMU();
        }
    }

    public boolean isActive() { return active; }

    public void setPose(double xIn, double yIn, double headingRad) {
        x = xIn;
        y = yIn;
        heading = headingRad;
        if (active) pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, xIn, yIn, AngleUnit.RADIANS, headingRad));
    }

    public void update() {
        if (!active) return;
        pinpoint.update();
        Pose2D p = pinpoint.getPosition();
        x = p.getX(DistanceUnit.INCH);
        y = p.getY(DistanceUnit.INCH);
        heading = p.getHeading(AngleUnit.RADIANS);
    }

    public String getStatus() {
        return active ? String.valueOf(pinpoint.getDeviceStatus()) : "missing";
    }

    public boolean ready() {
        return active && "READY".equals(getStatus()) && Double.isFinite(x)
                && Double.isFinite(y) && Double.isFinite(heading);
    }

    public double vx() { return ready() ? pinpoint.getVelX(DistanceUnit.CM) : Double.NaN; }
    public double vy() { return ready() ? pinpoint.getVelY(DistanceUnit.CM) : Double.NaN; }
    public double speedInPerSec() {
        return ready() ? Math.hypot(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH)) : Double.NaN;
    }
    public double omegaDegPerSec() {
        return ready() ? pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES) : Double.NaN;
    }

    public double getX() { return x; }
    public double getY() { return y; }
    public double getHeading() { return heading; }
}
