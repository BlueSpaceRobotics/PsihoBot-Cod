package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Byebye Gearbox + Odometry Check", group = "Byebye")
public class GearboxOdometryCheck extends OpMode {
    private PinpointOdometry odo;
    private com.qualcomm.robotcore.hardware.DistanceSensor distance;
    private com.qualcomm.hardware.gobilda.GoBildaPinpointDriver pods;
    private long sensorLog;
    private String range = "waiting";
    private double x, y, h;
    private boolean baseline, lastA;
    private String left, right;

    private String describe(String name, int port) {
        Servo s = hardwareMap.tryGet(Servo.class, name);
        if (s == null) return name + " missing";
        return name + " " + s.getConnectionInfo() + (s.getPortNumber() == port ? "" : " CHECK PORT");
    }

    @Override public void init() {
        left = describe(ByebyeConfig.LEFT_GEARBOX, 2);
        right = describe(ByebyeConfig.RIGHT_GEARBOX, 0);
        // Same offsets, pod settings and IMU reset as Byebye. No actuator commands.
        odo = new PinpointOdometry(hardwareMap);
        pods = hardwareMap.tryGet(com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.class, "pinpoint");
        distance = hardwareMap.tryGet(com.qualcomm.robotcore.hardware.DistanceSensor.class, "senzorDistanta");
    }

    @Override public void init_loop() { sample(false); }
    @Override public void loop() { sample(true); }

    private void sample(boolean running) {
        telemetry.addData("Expansion servo 2", left);
        telemetry.addData("Control servo 0", right);
        odo.update();
        String status = odo.getStatus();
        telemetry.addData("Pinpoint", status);
        String ticks = pods != null && "READY".equals(status)
                ? pods.getEncoderX() + " / " + pods.getEncoderY() : "unavailable";
        long now = System.nanoTime();
        if (sensorLog == 0 || now - sensorLog >= 500000000L) {
            sensorLog = now;
            range = "missing";
            if (distance != null) {
                double mm = distance.getDistance(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM);
                range = mm > 0 && mm <= 2000 ? Math.round(mm) + " mm" : "invalid/out of range: " + mm;
            }
            android.util.Log.i("ByebyeSensors", status + " X/Y " + ticks + " distance " + range);
        }
        telemetry.addData("Pod ticks X/Y", ticks);
        telemetry.addData("Distance", range);
        boolean press = gamepad1.a && !lastA;
        lastA = gamepad1.a;
        double xx = odo.getX(), yy = odo.getY(), hh = odo.getHeading();
        if (!running || !"READY".equals(status) || !Double.isFinite(xx)
                || !Double.isFinite(yy) || !Double.isFinite(hh)) {
            baseline = false;
            telemetry.addLine("Keep stationary through calibration. Wait for READY.");
            return;
        }
        if (!baseline || press) {
            x = xx; y = yy; h = hh; baseline = true;
        }
        double dx = xx-x, dy = yy-y;
        telemetry.addLine("Cross resets display origin only");
        telemetry.addData("Forward cm", "%.2f", 2.54*(dx*Math.cos(h)+dy*Math.sin(h)));
        telemetry.addData("Left cm", "%.2f", 2.54*(dy*Math.cos(h)-dx*Math.sin(h)));
        telemetry.addData("Turn deg", "%.2f", Math.toDegrees(Math.atan2(Math.sin(hh-h), Math.cos(hh-h))));
        telemetry.addData("Displacement cm", "%.2f", 2.54*Math.hypot(dx,dy));
    }
}
