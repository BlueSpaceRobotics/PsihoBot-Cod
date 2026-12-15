package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrivePetru;

import java.util.List;
import java.util.Locale;

@TeleOp(name = "Byebye")
public class ByebyeTeleOp extends OpMode {

    static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIR =
            RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD;
    static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIR =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

    static final double STICK_DEADZONE = 0.08;
    static final double TRIGGER_THRESHOLD = 0.5;
    static final double DRIVE_EXPO = 1.5;
    static final double TURN_EXPO = 1.5;
    static final double SLOW_MODE_SCALE = 0.4;
    static final boolean ROTATE_POSITIVE_IS_CLOCKWISE = true;
    static final double HOLD_SIGN = ROTATE_POSITIVE_IS_CLOCKWISE ? -1.0 : 1.0;
    static final double AIM_SIGN = ROTATE_POSITIVE_IS_CLOCKWISE ? 1.0 : -1.0;
    static final boolean DRIVE_VOLTAGE_COMP = true;
    static final double DRIVE_MAX_VOLTAGE_BOOST = 1.25;

    static final boolean HEADING_HOLD_DEFAULT = false;
    static final double HEADING_HOLD_KP = 1.2;
    static final double HEADING_HOLD_MAX_TURN = 0.4;
    static final double HEADING_HOLD_DEADBAND = Math.toRadians(1.0);
    static final long HEADING_HOLD_DELAY_MS = 250;

    static final double START_X = 72.0, START_Y = 9.0, START_HEADING_DEG = 90.0;

    static final double ROBOT_AIM_KP = 0.02;
    static final double ROBOT_AIM_MAX_TURN = 0.5;
    static final double ROBOT_AIM_DEADBAND_DEG = 0.7;
    static final double READY_AIM_TOLERANCE_DEG = 1.5;

    static final double REFERENCE_VOLTAGE = 12.0;
    static final long VOLTAGE_READ_MS = 250;
    static final double OUTTAKE_STEP = 0.05;
    static final int OUTTAKE_MAX_LEVEL = 20;
    static final double DISTANCE_FILTER_ALPHA = 0.3;
    static final long SPINUP_MS = 1200;
    static final double SPINUP_RESET_DELTA = 0.03;

    static final double INTAKE_FRONT = -1.0, INTAKE_BACK = -1.0;
    static final double REVERSE_FRONT = 0.5, REVERSE_BACK = 1.0;
    static final double SENSOR_STOP_MM = 20;
    static final int SENSOR_CONFIRM_READS = 2;

    static final double RAMP_POS_A = 0.2, RAMP_POS_B = 0.4;
    static final double MANUTA_POS_A = 0.4, MANUTA_POS_B = 0.2;
    static final double ANGLE_START = 0.6, ANGLE_STEP = 0.02, ANGLE_MIN = 0.0, ANGLE_MAX = 1.0;

    static final String TURELA_NAME = "turela";
    static final double TURELA_POS = 0.5;

    private enum TransferMode { OFF, INTAKE, REVERSE }

    private static class ButtonEdge {
        private boolean last = false;
        boolean pressed(boolean now) {
            boolean result = now && !last;
            last = now;
            return result;
        }
    }

    private final ButtonEdge resetYawButton = new ButtonEdge();
    private final ButtonEdge fieldCentricButton = new ButtonEdge();
    private final ButtonEdge headingHoldButton = new ButtonEdge();
    private final ButtonEdge rightBumperButton = new ButtonEdge();
    private final ButtonEdge leftBumperButton = new ButtonEdge();
    private final ButtonEdge transferButton = new ButtonEdge();
    private final ButtonEdge transferReverseButton = new ButtonEdge();
    private final ButtonEdge rampaButton = new ButtonEdge();
    private final ButtonEdge manutaButton = new ButtonEdge();
    private final ButtonEdge unghiUpButton = new ButtonEdge();
    private final ButtonEdge unghiDownButton = new ButtonEdge();
    private final ButtonEdge logShotButton = new ButtonEdge();

    private final MecanumDrivePetru drive = new MecanumDrivePetru();
    private List<LynxModule> hubs;
    private IMU imu;
    private VoltageSensor batteryVoltage;

    private FlywheelController flywheel;
    private GoalVision vision;
    private PinpointOdometry odom;

    private DcMotor spate_transfer;
    private DcMotor fata_transfer;
    private Servo UnghiServo;
    private Servo servoRampa;
    private Servo servoManutaTransfer;
    private Servo turela;
    private DistanceSensor senzorDistantaFata;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime turnReleaseTimer = new ElapsedTime();
    private final ElapsedTime spinupTimer = new ElapsedTime();

    private double heading = 0;
    private boolean fieldCentric = true;
    private boolean headingHoldEnabled = HEADING_HOLD_DEFAULT;
    private boolean holdingHeading = false;
    private double heldHeading = 0;
    private boolean slowMode = false;
    private boolean aimHeld = false;
    private boolean aimAssisting = false;
    private double sentForward = 0, sentRight = 0, sentRotate = 0;

    private double goalDistanceIn = Double.NaN;

    private int outtakeLevel = 0;
    private boolean autoValid = false;
    private boolean autoActive = false;
    private double lastAutoPower = 0, lastAutoHood = ANGLE_START;
    private double wantedPower = 0;
    private double spinupPower = 0;
    private double sentPower = 0;
    private double voltage = REFERENCE_VOLTAGE;

    private boolean wasReady = false;
    private boolean ledInit = false;

    private TransferMode transferMode = TransferMode.OFF;
    private double vitezaTransferFata = 0;
    private double vitezaTransferSpate = 0;
    private double distanta = Double.NaN;
    private int closeReads = 0;

    private boolean rampaToggled = false;
    private boolean manutaToggled = false;
    private double pozitieServoRampa = RAMP_POS_A;
    private double pozitieServoManutaTransfer = MANUTA_POS_A;
    private double positionUnghiServo = ANGLE_START;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        telemetry.setMsTransmissionInterval(100);

        drive.init(hardwareMap);

        DcMotorEx outtakeMotor = hardwareMap.get(DcMotorEx.class, "outtake");
        flywheel = new FlywheelController(outtakeMotor);

        spate_transfer = hardwareMap.dcMotor.get("spate_transfer");
        spate_transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        spate_transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        spate_transfer.setDirection(DcMotorSimple.Direction.FORWARD);

        fata_transfer = hardwareMap.dcMotor.get("fata_transfer");
        fata_transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fata_transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fata_transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        UnghiServo = hardwareMap.servo.get("Unghi_Servo");
        UnghiServo.setPosition(positionUnghiServo);
        servoRampa = hardwareMap.servo.get("servoRampa");
        servoRampa.setPosition(pozitieServoRampa);
        servoManutaTransfer = hardwareMap.servo.get("ServoManutaTransfer");
        servoManutaTransfer.setPosition(pozitieServoManutaTransfer);
        turela = hardwareMap.tryGet(Servo.class, TURELA_NAME);
        if (turela != null) turela.setPosition(TURELA_POS);

        senzorDistantaFata = hardwareMap.get(DistanceSensor.class, "senzorDistanta");
        batteryVoltage = hardwareMap.voltageSensor.iterator().next();

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO_DIR, USB_DIR)));

        vision = new GoalVision(hardwareMap);
        vision.start();
        odom = new PinpointOdometry(hardwareMap);

        double v = batteryVoltage.getVoltage();
        if (v > 1) voltage = v;
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        updateVoltage();
        YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();

        if (gamepad1.x) vision.setAlliance(GoalVision.Alliance.BLUE);
        if (gamepad1.b) vision.setAlliance(GoalVision.Alliance.RED);
        vision.update();

        telemetry.addData("Status", "Pick alliance (X = BLUE, B = RED), point robot forward, press START");
        telemetry.addData("Alliance", vision.getAlliance());
        telemetry.addData("Limelight", !vision.isConnected() ? "MISSING (name it 'limelight')"
                : vision.goalVisible ? String.format(Locale.US, "CELL %d seen (%d tags), tx %.1f, dist %s",
                vision.goalCell, vision.goalTagCount, vision.goalTx, distText())
                : "connected, no " + vision.getAlliance() + " tags");
        telemetry.addData("Tag IDs seen", vision.idsSeen);
        telemetry.addData("Pinpoint", odom.getStatus());
        telemetry.addData("Turela servo", turela != null ? "holding " + TURELA_POS : "not in config (skipped)");
        telemetry.addData("Yaw / Pitch / Roll", "%.1f / %.1f / %.1f",
                a.getYaw(AngleUnit.DEGREES), a.getPitch(AngleUnit.DEGREES), a.getRoll(AngleUnit.DEGREES));
        telemetry.addData("Distance sensor (mm)", "%.1f", senzorDistantaFata.getDistance(DistanceUnit.MM));
        telemetry.addData("Battery (V)", "%.2f", voltage);
        telemetry.update();
    }

    @Override
    public void start() {
        imu.resetYaw();
        loopTimer.reset();
        voltageTimer.reset();
        turnReleaseTimer.reset();
        spinupTimer.reset();
        odom.setPose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
        heading = angles.getYaw(AngleUnit.RADIANS);

        updateVoltage();
        odom.update();
        updateVision();
        handleDrive();
        handleOuttake();
        handleTransfer();
        handleServos();
        applyOutputs();
        updateFeedback();
        sendTelemetry(angles);
    }

    @Override
    public void stop() {
        drive.drive(0, 0, 0);
        flywheel.stop();
        vision.stop();
        fata_transfer.setPower(0);
        spate_transfer.setPower(0);
    }

    private void updateVision() {
        vision.update();
        if (vision.goalVisible && !Double.isNaN(vision.goalDistanceIn)) {
            goalDistanceIn = Double.isNaN(goalDistanceIn)
                    ? vision.goalDistanceIn
                    : goalDistanceIn + DISTANCE_FILTER_ALPHA * (vision.goalDistanceIn - goalDistanceIn);
        } else if (!vision.goalVisible) {
            goalDistanceIn = Double.NaN;
        }
    }

    private void handleDrive() {
        if (resetYawButton.pressed(gamepad1.options)) {
            imu.resetYaw();
            heading = 0;
            holdingHeading = false;
            turnReleaseTimer.reset();
        }
        if (fieldCentricButton.pressed(gamepad1.share)) fieldCentric = !fieldCentric;
        if (headingHoldButton.pressed(gamepad1.touchpad)) headingHoldEnabled = !headingHoldEnabled;

        aimHeld = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        slowMode = gamepad1.right_trigger > TRIGGER_THRESHOLD;
        double scale = slowMode ? SLOW_MODE_SCALE : 1.0;

        double rawForward = -gamepad1.left_stick_y;
        double rawRight = gamepad1.left_stick_x;
        double mag = Math.hypot(rawForward, rawRight);
        double forward = 0, right = 0;
        if (mag > STICK_DEADZONE) {
            double scaled = Math.min(1.0, (mag - STICK_DEADZONE) / (1.0 - STICK_DEADZONE));
            double k = Math.pow(scaled, DRIVE_EXPO) / mag;
            forward = rawForward * k * scale;
            right = rawRight * k * scale;
        }

        double rawTurn = gamepad1.right_stick_x;
        boolean driverTurning = Math.abs(rawTurn) >= STICK_DEADZONE;
        double rotate = 0;
        if (driverTurning) {
            double scaled = Math.min(1.0, (Math.abs(rawTurn) - STICK_DEADZONE) / (1.0 - STICK_DEADZONE));
            rotate = Math.signum(rawTurn) * Math.pow(scaled, TURN_EXPO) * scale;
        }

        aimAssisting = aimHeld && vision.goalVisible && !driverTurning;

        if (driverTurning || !headingHoldEnabled || aimAssisting) {
            holdingHeading = false;
            turnReleaseTimer.reset();
        } else if (!holdingHeading && turnReleaseTimer.milliseconds() >= HEADING_HOLD_DELAY_MS) {
            holdingHeading = true;
            heldHeading = heading;
        }
        if (holdingHeading) {
            double error = AngleUnit.normalizeRadians(heldHeading - heading);
            rotate = Math.abs(error) < HEADING_HOLD_DEADBAND
                    ? 0
                    : Range.clip(HOLD_SIGN * HEADING_HOLD_KP * error, -HEADING_HOLD_MAX_TURN, HEADING_HOLD_MAX_TURN);
        }
        if (aimAssisting) {
            double tx = vision.goalTxFiltered;
            rotate = Math.abs(tx) < ROBOT_AIM_DEADBAND_DEG
                    ? 0
                    : Range.clip(AIM_SIGN * ROBOT_AIM_KP * tx, -ROBOT_AIM_MAX_TURN, ROBOT_AIM_MAX_TURN);
        }

        if (!fieldCentric || slowMode) {
            sentForward = forward;
            sentRight = right;
        } else {
            double c = Math.cos(heading), s = Math.sin(heading);
            sentRight = right * c + forward * s;
            sentForward = -right * s + forward * c;
        }
        sentRotate = rotate;

        if (DRIVE_VOLTAGE_COMP) {
            double boost = Range.clip(REFERENCE_VOLTAGE / voltage, 1.0, DRIVE_MAX_VOLTAGE_BOOST);
            double f = sentForward * boost, r = sentRight * boost, t = sentRotate * boost;
            double m = Math.max(Math.max(Math.abs(f), Math.abs(r)), Math.abs(t));
            if (m > 1.0) {
                f /= m;
                r /= m;
                t /= m;
            }
            drive.drive(f, r, t);
        } else {
            drive.drive(sentForward, sentRight, sentRotate);
        }
    }

    private void handleOuttake() {
        if (rightBumperButton.pressed(gamepad1.right_bumper)) outtakeLevel++;
        if (leftBumperButton.pressed(gamepad1.left_bumper)) outtakeLevel--;
        outtakeLevel = Math.max(-OUTTAKE_MAX_LEVEL, Math.min(OUTTAKE_MAX_LEVEL, outtakeLevel));
        wantedPower = outtakeLevel * OUTTAKE_STEP;

        autoActive = false;
        if (aimHeld) {
            if (!Double.isNaN(goalDistanceIn)) {
                lastAutoPower = ShotInterpolator.powerFor(goalDistanceIn);
                lastAutoHood = ShotInterpolator.hoodFor(goalDistanceIn);
                autoValid = true;
            }
            if (autoValid) {
                wantedPower = lastAutoPower;
                autoActive = true;
                setHood(lastAutoHood);
            }
        } else {
            autoValid = false;
        }

        if (Math.abs(wantedPower - spinupPower) > SPINUP_RESET_DELTA) {
            spinupPower = wantedPower;
            spinupTimer.reset();
        }

        if (logShotButton.pressed(gamepad2.x)) {
            telemetry.log().add(String.format(Locale.US, "SHOT d=%.1f power=%.2f hood=%.2f",
                    goalDistanceIn, wantedPower, positionUnghiServo));
        }
    }

    private void updateVoltage() {
        if (voltageTimer.milliseconds() >= VOLTAGE_READ_MS) {
            double v = batteryVoltage.getVoltage();
            if (v > 1) voltage = v;
            voltageTimer.reset();
        }
    }

    private void setHood(double pos) {
        pos = Range.clip(pos, ANGLE_MIN, ANGLE_MAX);
        if (Math.abs(pos - positionUnghiServo) > 0.004) {
            positionUnghiServo = pos;
            UnghiServo.setPosition(positionUnghiServo);
        }
    }

    private void handleTransfer() {
        if (transferButton.pressed(gamepad1.y)) {
            transferMode = (transferMode == TransferMode.INTAKE) ? TransferMode.OFF : TransferMode.INTAKE;
        }
        if (transferReverseButton.pressed(gamepad1.a)) {
            transferMode = (transferMode == TransferMode.REVERSE) ? TransferMode.OFF : TransferMode.REVERSE;
        }

        if (transferMode == TransferMode.INTAKE) {
            distanta = senzorDistantaFata.getDistance(DistanceUnit.MM);
            if (!Double.isNaN(distanta) && distanta < SENSOR_STOP_MM) {
                if (++closeReads >= SENSOR_CONFIRM_READS) {
                    transferMode = TransferMode.OFF;
                    closeReads = 0;
                    gamepad1.rumble(150);
                }
            } else {
                closeReads = 0;
            }
        } else {
            closeReads = 0;
        }

        switch (transferMode) {
            case INTAKE:
                vitezaTransferFata = INTAKE_FRONT;
                vitezaTransferSpate = INTAKE_BACK;
                break;
            case REVERSE:
                vitezaTransferFata = REVERSE_FRONT;
                vitezaTransferSpate = REVERSE_BACK;
                break;
            default:
                vitezaTransferFata = 0;
                vitezaTransferSpate = 0;
        }
    }

    private void handleServos() {
        if (rampaButton.pressed(gamepad1.x)) {
            rampaToggled = !rampaToggled;
            pozitieServoRampa = rampaToggled ? RAMP_POS_B : RAMP_POS_A;
            servoRampa.setPosition(pozitieServoRampa);
        }
        if (manutaButton.pressed(gamepad1.b)) {
            manutaToggled = !manutaToggled;
            pozitieServoManutaTransfer = manutaToggled ? MANUTA_POS_B : MANUTA_POS_A;
            servoManutaTransfer.setPosition(pozitieServoManutaTransfer);
        }

        boolean up = unghiUpButton.pressed(gamepad1.dpad_up);
        boolean down = unghiDownButton.pressed(gamepad1.dpad_down);
        if ((up || down) && !autoActive) {
            double p = positionUnghiServo;
            if (up) p += ANGLE_STEP;
            if (down) p -= ANGLE_STEP;
            positionUnghiServo = Range.clip(p, ANGLE_MIN, ANGLE_MAX);
            UnghiServo.setPosition(positionUnghiServo);
        }
    }

    private void applyOutputs() {
        sentPower = Range.clip(wantedPower * REFERENCE_VOLTAGE / Math.max(voltage, 6.0), -1.0, 1.0);
        flywheel.setOpenLoop(sentPower);
        flywheel.update(voltage);
        fata_transfer.setPower(vitezaTransferFata);
        spate_transfer.setPower(vitezaTransferSpate);
    }

    private boolean isAimed() {
        if (!aimHeld) return true;
        return vision.goalVisible && Math.abs(vision.goalTxFiltered) < READY_AIM_TOLERANCE_DEG;
    }

    private void updateFeedback() {
        boolean ready = Math.abs(wantedPower) > 0.01 && spinupTimer.milliseconds() >= SPINUP_MS && isAimed();
        if (ready && !wasReady) gamepad1.rumble(200);
        if (ready != wasReady || !ledInit) {
            gamepad1.setLedColor(ready ? 0 : 1, ready ? 1 : 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
            ledInit = true;
        }
        wasReady = ready;
    }

    private String distText() {
        if (!vision.has3d) return "no 3D (turn on Full 3D in the pipeline)";
        return String.format(Locale.US, "%.1f in", vision.goalDistanceIn);
    }

    private void sendTelemetry(YawPitchRollAngles a) {
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        telemetry.addData("READY TO SHOOT", wasReady);
        telemetry.addData("Loop (ms)", "%.1f", loopMs);
        telemetry.addData("Battery (V)", "%.2f", voltage);
        telemetry.addData("Alliance", vision.getAlliance());
        telemetry.addData("Drive mode", (fieldCentric && !slowMode ? "FIELD-CENTRIC" : "ROBOT-CENTRIC") + (slowMode ? " (slow)" : ""));
        telemetry.addData("Heading hold", !headingHoldEnabled ? "disabled"
                : holdingHeading ? String.format(Locale.US, "%.1f deg", Math.toDegrees(heldHeading)) : "armed");

        telemetry.addData("Auto-aim (hold LT)", !aimHeld ? "off"
                : aimAssisting ? String.format(Locale.US, "turning, tx %.1f", vision.goalTxFiltered)
                : vision.goalVisible ? "tag seen" : "searching for tags");
        telemetry.addData("Limelight", !vision.isConnected() ? "MISSING"
                : vision.goalVisible ? String.format(Locale.US, "CELL %d (%d tags) dist %s",
                vision.goalCell, vision.goalTagCount, distText()) : "no alliance tags");
        telemetry.addData("Tag IDs seen", vision.idsSeen);
        telemetry.addData("Goal distance (in)", "%.1f", goalDistanceIn);

        telemetry.addData("Outtake", "%s  set %.2f  sent %.2f", autoActive ? "AUTO" : "MANUAL", wantedPower, sentPower);
        telemetry.addData("Outtake rpm (needs encoder)", "%.0f", flywheel.getMeasuredRpm());
        telemetry.addData("Transfer", transferMode);
        telemetry.addData("Unghi / Rampa / Manuta", "%.2f / %.2f / %.2f",
                positionUnghiServo, pozitieServoRampa, pozitieServoManutaTransfer);
        telemetry.addData("Turela", turela != null ? String.format(Locale.US, "holding %.2f", TURELA_POS) : "not in config");

        telemetry.addData("Pinpoint pose (in, deg)", odom.isActive()
                ? String.format(Locale.US, "%.1f, %.1f, %.0f (%s)", odom.getX(), odom.getY(),
                Math.toDegrees(odom.getHeading()), odom.getStatus())
                : "missing");
        telemetry.addData("Yaw / Pitch / Roll", "%.1f / %.1f / %.1f",
                a.getYaw(AngleUnit.DEGREES), a.getPitch(AngleUnit.DEGREES), a.getRoll(AngleUnit.DEGREES));
        telemetry.addData("Sent fwd/right/rot", "%.2f / %.2f / %.2f", sentForward, sentRight, sentRotate);
        telemetry.addData("Distanta sensor (last, mm)", "%.1f", distanta);
        telemetry.update();
    }
}
