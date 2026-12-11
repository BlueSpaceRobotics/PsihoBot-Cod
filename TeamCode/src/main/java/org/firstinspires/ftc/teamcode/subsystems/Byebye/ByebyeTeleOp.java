package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

@TeleOp(name = "Byebye_Test", group = "Byebye")
public class ByebyeTeleOp extends OpMode {
    private Follower follower;
    private VoltageCompensator voltage;
    private Intake intake;
    private Launcher launcher;
    private LimelightVision limelight;
    private FieldView fieldView;
    private TelemetryManager panels;

    private final ButtonEdge resetHeadingButton = new ButtonEdge();
    private final ButtonEdge fieldCentricButton = new ButtonEdge();
    private final ButtonEdge intakeButton = new ButtonEdge();
    private final ButtonEdge launcherButton = new ButtonEdge();
    private final ButtonEdge rpmUpButton = new ButtonEdge();
    private final ButtonEdge rpmDownButton = new ButtonEdge();
    private final ButtonEdge hoodUpButton = new ButtonEdge();
    private final ButtonEdge hoodDownButton = new ButtonEdge();
    private final ButtonEdge resetCountButton = new ButtonEdge();

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime turnReleaseTimer = new ElapsedTime();
    private final DriveShaper shaper = new DriveShaper();
    private boolean holdingHeading = false;
    private double heldHeading = 0.0;
    private boolean fieldCentric = true;
    private boolean aiming = false;
    private double distanceToTarget = 0.0;

    @Override
    public void init() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(ByebyeConfig.START_X, ByebyeConfig.START_Y, Math.toRadians(ByebyeConfig.START_HEADING_DEG)));
        follower.update();

        voltage = new VoltageCompensator(hardwareMap);
        intake = new Intake(hardwareMap, voltage);
        launcher = new Launcher(hardwareMap, voltage);
        limelight = new LimelightVision(hardwareMap);
        fieldView = new FieldView();
    }

    @Override
    public void init_loop() {
        follower.update();
        voltage.update();
        Pose pose = follower.pose();
        limelight.update(Math.toDegrees(pose.heading()));
        fieldView.draw(pose, ByebyeConfig.TARGET_X, ByebyeConfig.TARGET_Y, false);

        panels.addData("Status", "Ready. Press START");
        panels.addData("Intake color sensor", intake.hasSensor() ? "found" : "missing");
        panels.addData("Second launcher motor", launcher.hasSecondMotor() ? "found" : "missing");
        panels.addData("Limelight", limelight.isConnected() ? "found" : "missing");
        panels.addData("Battery (V)", String.format(Locale.US, "%.2f", voltage.getVoltage()));
        panels.update(telemetry);
    }

    @Override
    public void start() {
        loopTimer.reset();
        turnReleaseTimer.reset();
        shaper.reset();
    }

    @Override
    public void loop() {
        voltage.update();
        Pose pose = follower.pose();
        double heading = pose.heading();
        limelight.update(Math.toDegrees(heading));

        handleDrive(pose, heading);
        handleMechanisms();

        follower.update();
        intake.update();
        launcher.update();

        if (launcher.consumeShotFired()) {
            intake.onBallLaunched();
        }

        fieldView.draw(follower.pose(), ByebyeConfig.TARGET_X, ByebyeConfig.TARGET_Y, aiming);
        sendTelemetry();
    }

    private void handleDrive(Pose pose, double heading) {
        if (resetHeadingButton.pressed(gamepad1.options)) {
            follower.setHeading(Math.toRadians(ByebyeConfig.DRIVER_FORWARD_DEG));
            heading = Math.toRadians(ByebyeConfig.DRIVER_FORWARD_DEG);
            holdingHeading = false;
            turnReleaseTimer.reset();
        }
        if (fieldCentricButton.pressed(gamepad1.share)) {
            fieldCentric = !fieldCentric;
        }

        double speedScale = gamepad1.right_bumper ? ByebyeConfig.SLOW_MODE_SCALE : 1.0;
        shaper.update(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, speedScale);
        double forward = shaper.getForward();
        double strafe = shaper.getStrafe();
        double turn = shaper.getTurn();
        boolean driverTurning = Math.abs(gamepad1.right_stick_x) >= ByebyeConfig.STICK_DEADZONE;

        double dx = ByebyeConfig.TARGET_X - pose.x();
        double dy = ByebyeConfig.TARGET_Y - pose.y();
        distanceToTarget = Math.hypot(dx, dy);

        aiming = gamepad1.left_trigger > ByebyeConfig.TRIGGER_THRESHOLD;

        if (driverTurning || aiming || !ByebyeConfig.HEADING_HOLD) {
            holdingHeading = false;
            turnReleaseTimer.reset();
        } else if (!holdingHeading && turnReleaseTimer.milliseconds() >= ByebyeConfig.HEADING_HOLD_DELAY_MS) {
            holdingHeading = true;
            heldHeading = heading;
        }

        if (holdingHeading) {
            double holdError = AngleUnit.normalizeRadians(heldHeading - heading);
            turn = Range.clip(ByebyeConfig.HEADING_HOLD_KP * holdError, -ByebyeConfig.AIM_MAX_TURN, ByebyeConfig.AIM_MAX_TURN);
        }

        if (aiming) {
            if (ByebyeConfig.AIM_WITH_LIMELIGHT && limelight.hasTarget()) {
                turn = -ByebyeConfig.LIMELIGHT_AIM_KP * limelight.getTx();
            } else {
                double targetHeading = Math.atan2(dy, dx);
                double error = AngleUnit.normalizeRadians(targetHeading - heading);
                turn = ByebyeConfig.AIM_KP * error;
            }
            turn = Range.clip(turn, -ByebyeConfig.AIM_MAX_TURN, ByebyeConfig.AIM_MAX_TURN);
        }

        DrivePowers powers = new DrivePowers(forward, strafe, turn);
        if (fieldCentric) {
            powers = ManualDrive.fieldCentric(powers, heading, -Math.toRadians(ByebyeConfig.DRIVER_FORWARD_DEG));
        }
        follower.manual(powers);
    }

    private void handleMechanisms() {
        if (intakeButton.pressed(gamepad2.right_bumper)) {
            intake.toggle();
        }
        intake.setReversing(gamepad2.left_bumper);

        if (resetCountButton.pressed(gamepad2.b)) {
            intake.resetCount();
        }

        if (launcherButton.pressed(gamepad2.a)) {
            launcher.toggleEnabled();
        }

        if (ByebyeConfig.USE_SHOT_TABLE) {
            launcher.setTargetRpm(ShotTable.rpmFor(distanceToTarget));
            launcher.setHood(ShotTable.hoodFor(distanceToTarget));
        } else {
            if (rpmUpButton.pressed(gamepad2.dpad_up)) launcher.adjustTargetRpm(ByebyeConfig.LAUNCHER_RPM_STEP);
            if (rpmDownButton.pressed(gamepad2.dpad_down)) launcher.adjustTargetRpm(-ByebyeConfig.LAUNCHER_RPM_STEP);
            if (hoodUpButton.pressed(gamepad2.dpad_right)) launcher.adjustHood(ByebyeConfig.HOOD_STEP);
            if (hoodDownButton.pressed(gamepad2.dpad_left)) launcher.adjustHood(-ByebyeConfig.HOOD_STEP);
        }

        boolean shootHeld = gamepad2.right_trigger > ByebyeConfig.TRIGGER_THRESHOLD;
        launcher.requestShot(shootHeld && intake.hasBalls());
        intake.setFeeding(launcher.isFeeding());
    }

    private void sendTelemetry() {
        Pose pose = follower.pose();
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        panels.addData("Loop (ms)", String.format(Locale.US, "%.1f", loopMs));
        panels.addData("Battery (V)", String.format(Locale.US, "%.2f", voltage.getVoltage()));
        panels.addData("Drive mode", fieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
        panels.addData("X", String.format(Locale.US, "%.1f", pose.x()));
        panels.addData("Y", String.format(Locale.US, "%.1f", pose.y()));
        panels.addData("Heading (deg)", String.format(Locale.US, "%.1f", Math.toDegrees(pose.heading())));
        panels.addData("Aiming", aiming);
        panels.addData("Heading hold", holdingHeading ? String.format(Locale.US, "%.1f", Math.toDegrees(heldHeading)) : "off");
        panels.addData("Distance to target (in)", String.format(Locale.US, "%.1f", distanceToTarget));

        panels.addData("Intake state", intake.getState());
        panels.addData("Balls held", intake.hasSensor() ? String.valueOf(intake.getBallCount()) : "no sensor");
        panels.addData("Ball at sensor", intake.getCurrentBall());
        panels.addData("Hue", String.format(Locale.US, "%.0f", intake.getHue()));
        panels.addData("Saturation", String.format(Locale.US, "%.2f", intake.getSaturation()));

        panels.addData("Launcher state", launcher.getState());
        panels.addData("Target RPM", String.format(Locale.US, "%.0f", launcher.getTargetRpm()));
        panels.addData("Current RPM", String.format(Locale.US, "%.0f", launcher.getCurrentRpm()));
        panels.addData("Launcher power", String.format(Locale.US, "%.2f", launcher.getAppliedPower()));
        panels.addData("Hood", String.format(Locale.US, "%.2f", launcher.getHood()));
        panels.addData("Shots fired", launcher.getShotsFired());

        panels.addData("Limelight", limelight.isConnected() ? (limelight.hasTarget() ? "TARGET" : "no target") : "missing");
        if (limelight.hasTarget()) {
            panels.addData("tx", String.format(Locale.US, "%.2f", limelight.getTx()));
            panels.addData("ty", String.format(Locale.US, "%.2f", limelight.getTy()));
            panels.addData("ta", String.format(Locale.US, "%.2f", limelight.getTa()));
            panels.addData("Tags", limelight.getTagIds().toString());
            Pose3D botpose = limelight.getBotposeMT2();
            if (botpose != null) {
                panels.addData("Botpose MT2 (m)", String.format(Locale.US, "%.2f, %.2f", botpose.getPosition().x, botpose.getPosition().y));
            }
        }

        panels.update(telemetry);
    }

    @Override
    public void stop() {
        follower.stop();
        intake.stop();
        launcher.stop();
        limelight.stop();
    }
}
