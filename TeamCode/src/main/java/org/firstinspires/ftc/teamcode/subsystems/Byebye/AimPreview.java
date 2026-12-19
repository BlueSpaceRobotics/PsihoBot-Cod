package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/** No motor or servo writes. Run separately from the competition OpMode. */
@TeleOp(name = "Byebye Aim Preview", group = "Byebye")
public class AimPreview extends OpMode {
    private GoalVision vision;
    private DcMotorEx wheel;
    private int startTicks;
    private final TurretTracker preview = TurretTracker.smallWindow(1);

    @Override public void init() {
        vision = new GoalVision(hardwareMap);
        wheel = hardwareMap.tryGet(DcMotorEx.class, "outtake");
        if (wheel != null) startTicks = wheel.getCurrentPosition();
        telemetry.addData("Gearbox names found L/R", "%b / %b",
                hardwareMap.tryGet(com.qualcomm.robotcore.hardware.Servo.class, ByebyeConfig.LEFT_GEARBOX) != null,
                hardwareMap.tryGet(com.qualcomm.robotcore.hardware.Servo.class, ByebyeConfig.RIGHT_GEARBOX) != null);
        vision.diagnostics = true;
        vision.start();
    }

    @Override public void loop() {
        if (gamepad1.x) vision.setAlliance(GoalVision.Alliance.BLUE);
        if (gamepad1.b) vision.setAlliance(GoalVision.Alliance.RED);
        vision.update();
        double d = vision.goalDistanceIn;
        double error = vision.goalVisible ? vision.goalTxFiltered - ByebyeConfig.AIM_OFFSET_DEG : Double.NaN;
        double cmd = preview.update(System.nanoTime() / 1000000L, vision.goalVisible && !gamepad2.left_bumper, error * ByebyeConfig.TURRET_SIGN);
        telemetry.addData("Simulation only", "Square blue / Circle red / auto / pad2 L1 pauses");
        telemetry.addData("Alliance / selected ID (-1 = group)", "%s / %d", vision.getAlliance(), vision.selectedId());
        telemetry.addData("Visible IDs", vision.idsSeen);
        telemetry.addData("Frame age ms (-1 unavailable)", vision.staleness);
        telemetry.addData("Assumed camera pitch deg", ByebyeConfig.CAMERA_PITCH_DEG);
        if (!vision.tagReadings.isEmpty()) telemetry.addLine(vision.tagReadings);
        telemetry.addData("Pipeline 0", vision.frameStatus);
        telemetry.addData("Error deg / range in / virtual position", "%.2f / %.1f / %.3f", error, d, cmd);
        if (ShotInterpolator.inRange(d)) {
            telemetry.addData("Power / RPM / hood", "%.3f / %.0f / %.3f",
                    ShotInterpolator.powerFor(d), ShotInterpolator.rpmFor(d), ShotInterpolator.hoodFor(d));
        } else telemetry.addLine("No usable shot range");
        if (wheel != null) {
            if (gamepad1.a) startTicks = wheel.getCurrentPosition();
            telemetry.addData("Encoder delta (Cross zero)", wheel.getCurrentPosition() - startTicks);
        }
    }

    @Override public void stop() { if (vision != null) vision.stop(); }
}
