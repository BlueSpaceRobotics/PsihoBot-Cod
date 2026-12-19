package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.ButtonEdge;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.DriveShaper;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.FieldView;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.VoltageCompensator;
import org.firstinspires.ftc.teamcode.subsystems.DriveConfig;
import org.firstinspires.ftc.teamcode.subsystems.KeyboardServer;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeConfig;
import org.firstinspires.ftc.teamcode.subsystems.Pads;

import java.util.Locale;

@TeleOp(name = "Drive_Outtake")
public class DriveOuttakeTeleOp extends OpMode {
    private final MecanumDrive drive = new MecanumDrive();
    private final DriveShaper shaper = new DriveShaper();
    private final ElapsedTime sinceStart = new ElapsedTime();

    private final ButtonEdge modeButton = new ButtonEdge();
    private final ButtonEdge resetHeadingButton = new ButtonEdge();
    private final ButtonEdge resetPoseButton = new ButtonEdge();
    private final ButtonEdge powerUpButton = new ButtonEdge();
    private final ButtonEdge powerDownButton = new ButtonEdge();
    private final ButtonEdge stopButton = new ButtonEdge();
    private final ButtonEdge servoUpButton = new ButtonEdge();
    private final ButtonEdge servoDownButton = new ButtonEdge();

    private PinpointLocalizer localizer;
    private VoltageCompensator voltage;
    private FieldView fieldView;
    private DcMotor outtake;
    private Servo angleServo;

    private boolean fieldCentric = true;
    private double headingOffset = 0.0;
    private boolean drifting = false;
    private double driftStartHeading = 0.0;
    private boolean outtakeOn = false;
    private double outtakePower = OuttakeConfig.START_POWER;
    private double servoPosition = OuttakeConfig.SERVO_START;

    @Override
    public void init() {
        drive.init(hardwareMap);
//        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        localizer.setPose(new Pose(OuttakeConfig.START_X, OuttakeConfig.START_Y, Math.toRadians(OuttakeConfig.START_HEADING_DEG)));
        localizer.update();

        voltage = new VoltageCompensator(hardwareMap);
        fieldView = new FieldView();

        outtake = hardwareMap.tryGet(DcMotor.class, OuttakeConfig.OUTTAKE_MOTOR_NAME);
        if (outtake != null) {
            outtake.setDirection(OuttakeConfig.OUTTAKE_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        angleServo = hardwareMap.tryGet(Servo.class, OuttakeConfig.ANGLE_SERVO_NAME);
        servoPosition = OuttakeConfig.SERVO_START;
    }

    @Override
    public void init_loop() {
        localizer.update();
        Pose pose = localizer.pose();
        fieldView.draw(pose);
        telemetry.addLine("Robot still · front facing away from you · then START");
        addPoseTelemetry(pose);
        addMissingTelemetry();
        telemetry.update();
    }

    @Override
    public void start() {
        sinceStart.reset();
        shaper.reset();
    }

    private double heading(Pose pose) {
        return DriveConfig.FIELD_HEADING_REVERSED ? -pose.heading() : pose.heading();
    }

    @Override
    public void loop() {
        localizer.update();
        Pose pose = localizer.pose();
        double heading = heading(pose);
        Gamepad p1 = Pads.first(gamepad1);
        Gamepad p2 = Pads.second(gamepad2);

        if (modeButton.pressed(p1.back)) fieldCentric = !fieldCentric;

        boolean settling = sinceStart.milliseconds() < DriveConfig.FIELD_HEADING_SETTLE_MS;
        if (resetHeadingButton.pressed(p1.options) || settling) headingOffset = heading;

        if (resetPoseButton.pressed(p1.dpad_left)) {
            localizer.setPose(new Pose(OuttakeConfig.START_X, OuttakeConfig.START_Y, pose.heading()));
        }

        double driftTurn = 0.0;
        if (p1.b) driftTurn += DriveConfig.DRIFT_TURN_POWER;
        if (p1.x) driftTurn -= DriveConfig.DRIFT_TURN_POWER;
        boolean driftHeld = driftTurn != 0.0;
        if (driftHeld && !drifting) driftStartHeading = heading;
        drifting = driftHeld;

        double turnInput = driftHeld ? driftTurn : p1.right_stick_x;
        double speedScale = p1.right_trigger > DriveConfig.TRIGGER_THRESHOLD ? DriveConfig.SLOW_SCALE : 1.0;
        shaper.update(-p1.left_stick_y, p1.left_stick_x, turnInput, speedScale);

        double turned;
        if (fieldCentric) {
            turned = AngleUnit.normalizeRadians(heading - headingOffset);
        } else {
            turned = drifting ? AngleUnit.normalizeRadians(heading - driftStartHeading) : 0.0;
        }
        drive.driveRelativeTo(shaper.getForward(), shaper.getStrafe(), shaper.getTurn(), turned);

        if (powerUpButton.pressed(p1.right_bumper || p2.right_bumper)) outtakePower += OuttakeConfig.POWER_STEP;
        if (powerDownButton.pressed(p1.left_bumper || p2.left_bumper)) outtakePower -= OuttakeConfig.POWER_STEP;
        if (stopButton.pressed(p1.a || p2.a)) outtakeOn = !outtakeOn;
        outtakePower = Range.clip(outtakePower, -1.0, 1.0);

        if (servoUpButton.pressed(p1.dpad_up || p2.dpad_up)) servoPosition += OuttakeConfig.SERVO_STEP;
        if (servoDownButton.pressed(p1.dpad_down || p2.dpad_down)) servoPosition -= OuttakeConfig.SERVO_STEP;
        servoPosition = Range.clip(servoPosition, OuttakeConfig.SERVO_MIN, OuttakeConfig.SERVO_MAX);

        voltage.update();
        double wantedPower = outtakeOn ? outtakePower : 0.0;
        double appliedPower = OuttakeConfig.VOLTAGE_COMPENSATION ? voltage.scale(wantedPower) : wantedPower;
        if (outtake != null) outtake.setPower(appliedPower);
        if (angleServo != null) angleServo.setPosition(servoPosition);

        fieldView.draw(pose);

        telemetry.addData("Mode", fieldCentric ? "FIELD (Share = switch)" : "ROBOT (Share = switch)");
        addPoseTelemetry(pose);
        telemetry.addData("Outtake", String.format(Locale.US, "%s · set %.2f → %.2f sent (%.1f V)", outtakeOn ? "ON" : "OFF", outtakePower, appliedPower, voltage.getVoltage()));
        telemetry.addData("Angle servo", String.format(Locale.US, "%.2f", servoPosition));
        telemetry.addData("Drifting", drifting);
        telemetry.addData("Keyboard", KeyboardServer.status());
        telemetry.addLine("A outtake start/stop · Bumpers vitezaTransfer ± · D-pad ↑↓ servo · X/B drift · D-pad ← start spot · Options reset 'away'");
        addMissingTelemetry();
        telemetry.update();
    }

    private void addPoseTelemetry(Pose pose) {
        telemetry.addData("X / Y (in)", String.format(Locale.US, "%.1f / %.1f", pose.x(), pose.y()));
        telemetry.addData("Heading (deg)", String.format(Locale.US, "%.1f", Math.toDegrees(pose.heading())));
    }

    private void addMissingTelemetry() {
        if (outtake == null) telemetry.addLine("⚠ No motor named " + OuttakeConfig.OUTTAKE_MOTOR_NAME + " in the config");
        if (angleServo == null) telemetry.addLine("⚠ No servo named " + OuttakeConfig.ANGLE_SERVO_NAME + " in the config");
    }

    @Override
    public void stop() {
        drive.stop();
        if (outtake != null) outtake.setPower(0.0);
    }
}
