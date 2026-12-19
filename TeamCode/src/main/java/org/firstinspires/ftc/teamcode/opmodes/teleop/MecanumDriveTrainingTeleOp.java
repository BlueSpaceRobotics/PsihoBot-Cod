//package org.firstinspires.ftc.teamcode.opmodes.teleop;
//
//import com.pedropathing.revhub.localizers.PinpointLocalizer;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.hardware.Gamepad;
//
//import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//import org.firstinspires.ftc.teamcode.pedro.Constants;
//import org.firstinspires.ftc.teamcode.subsystems.DriveConfig;
//import org.firstinspires.ftc.teamcode.subsystems.KeyboardServer;
//import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
//import org.firstinspires.ftc.teamcode.subsystems.Pads;
//import org.firstinspires.ftc.teamcode.subsystems.Byebye.DriveShaper;
//
//import java.util.Locale;
//
//@TeleOp(name = "Antrenament_Sasiu")
//public class MecanumDriveTrainingTeleOp extends OpMode {
//    private final MecanumDrive drive = new MecanumDrive();
//    private final DriveShaper shaper = new DriveShaper();
//    private PinpointLocalizer localizer;
//    private boolean drifting = false;
//    private double driftStartHeading = 0.0;
//
//    @Override
//    public void init() {
//        drive.init(hardwareMap);
//        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
//        localizer.update();
//    }
//
//    @Override
//    public void start() {
//        shaper.reset();
//    }
//
//    private double heading() {
//        double raw = localizer.pose().heading();
//        return DriveConfig.FIELD_HEADING_REVERSED ? -raw : raw;
//    }
//
//    @Override
//    public void loop() {
//        localizer.update();
//        double heading = heading();
//        Gamepad pad = Pads.first(gamepad1);
//
//        double driftTurn = 0.0;
//        if (pad.right_bumper) driftTurn += DriveConfig.DRIFT_TURN_POWER;
//        if (pad.left_bumper) driftTurn -= DriveConfig.DRIFT_TURN_POWER;
//        boolean driftHeld = driftTurn != 0.0;
//
//        if (driftHeld && !drifting) {
//            driftStartHeading = heading;
//        }
//        drifting = driftHeld;
//
//        double turnInput = driftHeld ? driftTurn : pad.right_stick_x;
//
//        double speedScale = pad.right_trigger > DriveConfig.TRIGGER_THRESHOLD ? DriveConfig.SLOW_SCALE : 1.0;
//        shaper.update(-pad.left_stick_y, pad.left_stick_x, turnInput, speedScale);
//
//        double turned = drifting ? AngleUnit.normalizeRadians(heading - driftStartHeading) : 0.0;
//        drive.driveRelativeTo(shaper.getForward(), shaper.getStrafe(), shaper.getTurn(), turned);
//
//        telemetry.addLine("ROBOT-CENTRIC · stick up = robot's front");
//        telemetry.addLine("Left stick: move (no turning) · Right stick: spin in place");
//        telemetry.addLine("Bumpers: drift (spin while sliding the same way) · Right trigger: slow");
//        telemetry.addData("Keyboard", KeyboardServer.status());
//        telemetry.addData("Drifting", drifting ? String.format(Locale.US, "yes, turned %.0f deg", Math.toDegrees(turned)) : "no");
//        telemetry.addData("Forward / Strafe / Turn", String.format(Locale.US, "%.2f / %.2f / %.2f",
//                shaper.getForward(), shaper.getStrafe(), shaper.getTurn()));
//        telemetry.update();
//    }
//
//    @Override
//    public void stop() {
//        drive.stop();
//    }
//}
