package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.DriveConfig;
import org.firstinspires.ftc.teamcode.subsystems.KeyboardServer;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Pads;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.DriveShaper;

import java.util.Locale;

@TeleOp(name = "Field_Drive")
public class FieldDriveTeleOp extends OpMode {
    private final MecanumDrive drive = new MecanumDrive();
    private final DriveShaper shaper = new DriveShaper();
    private final ElapsedTime sinceStart = new ElapsedTime();
    private PinpointLocalizer localizer;
    private double headingOffset = 0.0;
    private boolean previousOptions = false;

    @Override
    public void init() {
        drive.init(hardwareMap);
//        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        localizer.update();
    }

    @Override
    public void init_loop() {
        localizer.update();
        telemetry.addLine("Point the robot's FRONT away from you, then press START.");
        telemetry.addData("Pinpoint heading (deg)", String.format(Locale.US, "%.1f", Math.toDegrees(localizer.pose().heading())));
        telemetry.update();
    }

    @Override
    public void start() {
        sinceStart.reset();
        shaper.reset();
    }

    private double heading() {
        double raw = localizer.pose().heading();
        return DriveConfig.FIELD_HEADING_REVERSED ? -raw : raw;
    }

    @Override
    public void loop() {
        localizer.update();
        double heading = heading();
        Gamepad pad = Pads.first(gamepad1);

        boolean settling = sinceStart.milliseconds() < DriveConfig.FIELD_HEADING_SETTLE_MS;
        boolean resetPressed = pad.options && !previousOptions;
        previousOptions = pad.options;
        if (settling || resetPressed) {
            headingOffset = heading;
        }

        double driftTurn = 0.0;
        if (pad.right_bumper) driftTurn += DriveConfig.DRIFT_TURN_POWER;
        if (pad.left_bumper) driftTurn -= DriveConfig.DRIFT_TURN_POWER;
        boolean drifting = driftTurn != 0.0;
        double turnInput = drifting ? driftTurn : pad.right_stick_x;

        double speedScale = pad.right_trigger > DriveConfig.TRIGGER_THRESHOLD ? DriveConfig.SLOW_SCALE : 1.0;
        shaper.update(-pad.left_stick_y, pad.left_stick_x, turnInput, speedScale);

        double turned = AngleUnit.normalizeRadians(heading - headingOffset);
        drive.driveRelativeTo(shaper.getForward(), shaper.getStrafe(), shaper.getTurn(), turned);

        telemetry.addLine("FIELD-CENTRIC · stick up = away from you, whichever way the robot faces");
        telemetry.addLine("Left stick: move (no turning) · Right stick: spin in place");
        telemetry.addLine("Bumpers: drift (spin while sliding) · Right trigger: slow · Options: reset 'away from me'");
        telemetry.addData("Keyboard", KeyboardServer.status());
        telemetry.addData("Drifting", drifting);
        telemetry.addData("Turned since reset (deg)", String.format(Locale.US, "%.1f", Math.toDegrees(turned)));
        telemetry.addData("Forward / Strafe / Turn", String.format(Locale.US, "%.2f / %.2f / %.2f",
                shaper.getForward(), shaper.getStrafe(), shaper.getTurn()));
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
    }
}
