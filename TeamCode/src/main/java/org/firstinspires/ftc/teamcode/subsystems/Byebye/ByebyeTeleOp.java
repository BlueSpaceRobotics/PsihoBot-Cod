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
import org.firstinspires.ftc.teamcode.subsystems.turret;
import org.firstinspires.ftc.teamcode.util.HubEnhancer;
import org.firstinspires.ftc.teamcode.util.OuttakeUtil;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.subsystems.Byebye.ByebyeConfig.*;

@TeleOp(name = "Byebye")
public class ByebyeTeleOp extends OpMode {

    static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIR =
            RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD;
    static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIR =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;


    private enum TransferMode { OFF, INTAKE, REVERSE }
    private enum TurretMode { AUTO, MANUAL }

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
    private final List<HubEnhancer> enhancedHubs = new ArrayList<>();
    private int hubLedColor = -1;
    private IMU imu;
    private VoltageSensor batteryVoltage;

    private FlywheelController flywheel;
    private DcMotorEx outtakeMotor;
    private double shooterAmps = Double.NaN;
    private final ElapsedTime currentTimer = new ElapsedTime();
    private final BasketAim basket = new BasketAim();
    private final ButtonEdge up = new ButtonEdge(), down = new ButtonEdge(),
            left = new ButtonEdge(), right = new ButtonEdge();
    private String alliance = "BLUE";
    private boolean allianceChosen = false;
    private double forwardIn = BLUE_FORWARD_IN, leftIn = BLUE_LEFT_IN;
    private boolean goalAnchored = false;
    private double goalX = 0.0, goalY = 0.0;
    private PinpointOdometry odom;

    private DcMotor spate_transfer;
    private DcMotor fata_transfer;
    private Servo UnghiServo;
    private Servo servoRampa;
    private Servo servoManutaTransfer;
    private final turret turretSub = new turret();
    private final OuttakeUtil outtakeUtil = new OuttakeUtil();
    private TurretMode turretMode = TurretMode.AUTO;
    private final ButtonEdge turretLeftButton = new ButtonEdge();
    private final ButtonEdge turretRightButton = new ButtonEdge();
    private final ButtonEdge turretAutoButton = new ButtonEdge();

    private boolean turretRequested;
    private int trackedId = -1;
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
    private final PidfController headingPid = new PidfController(HEADING_HOLD_KP, HEADING_HOLD_KI, HEADING_HOLD_KD);
    private boolean slowMode = false;
    private boolean shooterInhibited = false;
    private double sentForward = 0, sentRight = 0, sentRotate = 0;

    private double bearingError;
    private double goalDistanceIn = Double.NaN;

    private int outtakeLevel = 0;
    private double wantedPower = 0;
    private double spinupPower = 0;
    private double sentPower = 0;
    private double wantedRpm = 0;
    private double voltage = NOMINAL_VOLTAGE;

    private boolean wasReady = false;
    private boolean ledInit = false;

    private TransferMode transferMode = TransferMode.OFF;
    private double vitezaTransferFata = 0;
    private double vitezaTransferSpate = 0;
    private double distanta = Double.NaN;
    private final IntakeMonitor intakeMonitor = new IntakeMonitor();
    private boolean rampaToggled = false;
    private boolean manutaToggled = false;
    private double pozitieServoRampa = RAMP_POS_A;
    private double pozitieServoManutaTransfer = MANUTA_POS_A;
    private double positionUnghiServo = ANGLE_START;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            HubEnhancer enhanced = new HubEnhancer(hub);
            if (I2C_FAST_MODE) enhanced.setAllI2cBusSpeeds(HubEnhancer.I2cBusSpeed.FAST_400K);
            enhancedHubs.add(enhanced);
        }
        telemetry.setMsTransmissionInterval(100);

        drive.init(hardwareMap);

        outtakeMotor = hardwareMap.get(DcMotorEx.class, "outtake");
        flywheel = new FlywheelController(outtakeMotor);

        spate_transfer = hardwareMap.dcMotor.get("spate_transfer");
        spate_transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        spate_transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        spate_transfer.setDirection(DcMotorSimple.Direction.FORWARD);

        fata_transfer = hardwareMap.dcMotor.get("fata_transfer");
        fata_transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fata_transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fata_transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        UnghiServo = hardwareMap.tryGet(Servo.class, "Unghi_Servo");
        if (UnghiServo != null) {
            if (ENABLE_UNGHI_SERVO) {
                UnghiServo.setPosition(positionUnghiServo);
            } else {
                disablePwm(UnghiServo);
            }
        }
        servoRampa = hardwareMap.servo.get("servoRampa");
        servoRampa.setPosition(pozitieServoRampa);
        servoManutaTransfer = hardwareMap.servo.get("ServoManutaTransfer");
        servoManutaTransfer.setPosition(pozitieServoManutaTransfer);
        turretRequested = ENABLE_TURRET;
        syncTurretConfig();
        turret.FORWARD_POS = OLD_TURRET_FORWARD_POS;
        if (turretRequested) {
            turretSub.init(hardwareMap);
        }

        senzorDistantaFata = hardwareMap.tryGet(DistanceSensor.class, "senzorDistanta");
        batteryVoltage = hardwareMap.voltageSensor.iterator().next();

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO_DIR, USB_DIR)));

        odom = new PinpointOdometry(hardwareMap);

        double v = batteryVoltage.getVoltage();
        voltage = validVoltage(v);
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        updateVoltage();
        YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();

        odom.update();
        if (gamepad1.x && (!"BLUE".equals(alliance) || !allianceChosen)) {
            alliance = "BLUE"; allianceChosen = true; forwardIn = BLUE_FORWARD_IN; leftIn = BLUE_LEFT_IN;
        } else if (gamepad1.b && (!"RED".equals(alliance) || !allianceChosen)) {
            alliance = "RED"; allianceChosen = true; forwardIn = RED_FORWARD_IN; leftIn = RED_LEFT_IN;
        }
        if (!USE_FIELD_GOAL_COORDS) {
            double increment = gamepad1.right_bumper ? 10 : 1;
            if (up.pressed(gamepad1.dpad_up)) forwardIn += increment;
            if (down.pressed(gamepad1.dpad_down)) forwardIn -= increment;
            if (left.pressed(gamepad1.dpad_left)) leftIn += increment;
            if (right.pressed(gamepad1.dpad_right)) leftIn -= increment;
        }
        setHubLed(allianceColor());
        syncTurretConfig();
        if (turretRequested && ENABLE_TURRET && turretSub.isReady()) {
            turretSub.holdForward();
            turretSub.update();
        }
        telemetry.addLine("======== POSITIONS ========");
        telemetry.addData("🟢 TURRET POS", turretStatus());
        telemetry.addData("🟡 RAMPA / MANUTA / UNGHI", "RAMPA=%.2f  MANUTA=%.2f  UNGHI=%s",
                pozitieServoRampa, pozitieServoManutaTransfer,
                ENABLE_UNGHI_SERVO ? String.format(Locale.US, "%.2f", positionUnghiServo) : "DISABLED");
        telemetry.addLine("===========================");
        telemetry.addData("Alliance Square blue / Circle red",
                allianceChosen ? alliance : alliance + " (default - Square=BLUE / Circle=RED)");
        if (USE_FIELD_GOAL_COORDS) {
            double gx = "BLUE".equals(alliance) ? BLUE_GOAL_X_IN : RED_GOAL_X_IN;
            double gy = "BLUE".equals(alliance) ? BLUE_GOAL_Y_IN : RED_GOAL_Y_IN;
            telemetry.addData("Goal mode", "FIELD (%.1f, %.1f in)", gx, gy);
        } else {
            telemetry.addData("Basket forward / left (in)", "%.1f / %.1f", forwardIn, leftIn);
            telemetry.addLine("D-pad adjusts 1 in, R1 + D-pad 10 in. Stay still until READY.");
            if (Math.hypot(forwardIn, leftIn) < 1) telemetry.addLine("Basket unset - tracking locked");
        }
        telemetry.addData("Pinpoint", odom.getStatus());
        telemetry.addData("Turela servo", turretStatus());
        telemetry.addData("Yaw / Pitch / Roll", "%.1f / %.1f / %.1f",
                a.getYaw(AngleUnit.DEGREES), a.getPitch(AngleUnit.DEGREES), a.getRoll(AngleUnit.DEGREES));
        telemetry.addData("Distance sensor (mm)", "%.1f", distanceMm());
        telemetry.addData("Battery (V)", "%.2f", voltage);
        telemetry.update();
    }

    @Override
    public void start() {
        syncTurretConfig();
        turret.FORWARD_POS = OLD_TURRET_FORWARD_POS;
        goalAnchored = false;
        odom.update();
        if (odom.ready()) {
            anchorHive();
        }
        if (!ENABLE_UNGHI_SERVO && UnghiServo != null) {
            disablePwm(UnghiServo);
        }
        imu.resetYaw();
        headingPid.reset();
        turretMode = TurretMode.AUTO;
        turretLeftButton.pressed(gamepad1.dpad_left);
        turretRightButton.pressed(gamepad1.dpad_right);
        turretAutoButton.pressed(gamepad1.right_stick_button);
        unghiUpButton.pressed(gamepad1.dpad_up);
        unghiDownButton.pressed(gamepad1.dpad_down);
        rampaButton.pressed(gamepad1.x);
        manutaButton.pressed(gamepad1.b);
        if (turretRequested && ENABLE_TURRET && turretSub.isReady()) {
            turretSub.holdForward();
            turretSub.update();
        }
        loopTimer.reset();
        voltageTimer.reset();
        turnReleaseTimer.reset();
        spinupTimer.reset();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
        heading = angles.getYaw(AngleUnit.RADIANS);

        long nowMs = System.nanoTime() / 1000000L;
        updateVoltage();
        odom.update();
        updateBasket(nowMs);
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
        fata_transfer.setPower(0);
        spate_transfer.setPower(0);
        setHubLed(0x00FF00);   // back to the normal green
    }

    private void syncTurretConfig() {
        turret.LEFT_NAME = LEFT_GEARBOX;
        turret.RIGHT_NAME = RIGHT_GEARBOX;
        turret.MIN_POS = TURRET_MIN_POS;
        turret.MAX_POS = TURRET_MAX_POS;
        turret.DIRECTION_SIGN = TURRET_SIGN;
        turret.MAX_SLEW_DEG_S = PAIRED_RATE_DEG_S;
        turret.PIVOT_FORWARD_IN = TURRET_OFFSET_FORWARD_IN;
        turret.PIVOT_LEFT_IN = TURRET_OFFSET_LEFT_IN;
    }

    private void anchorHive() {
        if (!odom.ready()) return;
        if (USE_FIELD_GOAL_COORDS) {
            double sx = "BLUE".equals(alliance) ? BLUE_START_X_IN : RED_START_X_IN;
            double sy = "BLUE".equals(alliance) ? BLUE_START_Y_IN : RED_START_Y_IN;
            double sh = "BLUE".equals(alliance) ? BLUE_START_HEADING_DEG : RED_START_HEADING_DEG;
            odom.setPose(sx, sy, Math.toRadians(sh));
            goalX = "BLUE".equals(alliance) ? BLUE_GOAL_X_IN : RED_GOAL_X_IN;
            goalY = "BLUE".equals(alliance) ? BLUE_GOAL_Y_IN : RED_GOAL_Y_IN;
        } else {
            double sh = "BLUE".equals(alliance) ? BLUE_START_HEADING_DEG : RED_START_HEADING_DEG;
            odom.setPose(0.0, 0.0, Math.toRadians(sh));
            double h = odom.getHeading();
            double c = Math.cos(h), s = Math.sin(h);
            goalX = odom.getX() + forwardIn * c - leftIn * s;
            goalY = odom.getY() + forwardIn * s + leftIn * c;
        }
        outtakeUtil.GOAL_POSE_X = goalX;
        outtakeUtil.GOAL_POSE_Y = goalY;
        goalAnchored = true;
    }

    private static double wrapDeg(double deg) {
        double rad = Math.toRadians(deg);
        return Math.toDegrees(Math.atan2(Math.sin(rad), Math.cos(rad)));
    }

    private static void disablePwm(Servo s) {
        if (s == null) return;
        try {
            s.getClass().getMethod("setPwmDisable").invoke(s);
        } catch (Exception ignored) {
            // Platform/shim does not expose setPwmDisable()
        }
    }

    private String turretStatus() {
        if (!turretRequested) return "Preview only - outputs disabled";
        if (!turretSub.isReady()) return "Locked - " + turretSub.getDiag();
        if (!ENABLE_TURRET) return "Disabled";
        return String.format(Locale.US, "%s (%s) pos=%.3f cur=%.1f° tgt=%.1f°",
                turretMode, basket.status, turretSub.getServoPos(),
                turretSub.getCurrentAngleDeg(), turretSub.getTargetAngleDeg());
    }

    private void updateBasket(long nowMs) {
        syncTurretConfig();
        outtakeUtil.TURRET_OFFSET_X = TURRET_OFFSET_FORWARD_IN;
        outtakeUtil.TURRET_OFFSET_Y = TURRET_OFFSET_LEFT_IN;

        if (turretLeftButton.pressed(gamepad1.dpad_left)) {
            turretMode = TurretMode.MANUAL;
            turretSub.jogServoPos(-0.05);
        }
        if (turretRightButton.pressed(gamepad1.dpad_right)) {
            turretMode = TurretMode.MANUAL;
            turretSub.jogServoPos(0.05);
        }
        if (turretAutoButton.pressed(gamepad1.right_stick_button)) {
            turretMode = TurretMode.AUTO;
        }

        if (!goalAnchored && odom.ready()) {
            anchorHive();
        }

        if (goalAnchored && odom.ready()) {
            outtakeUtil.GOAL_POSE_X = goalX;
            outtakeUtil.GOAL_POSE_Y = goalY;
            outtakeUtil.update(odom, turretSub);
            goalDistanceIn = outtakeUtil.getDistanceIn();
            basket.bearing = outtakeUtil.getTurretAngleDeg();
            basket.command = turretSub.getCurrentAngleDeg();
            boolean paused = turretMode != TurretMode.AUTO || gamepad2.left_bumper
                    || !ENABLE_TURRET || !turretRequested;
            if (!paused && turretSub.isReady()) {
                turretSub.setTargetAngle(outtakeUtil.getTurretAngleDeg());
                basket.status = "Tracking";
            } else if (paused) {
                basket.status = turretMode == TurretMode.MANUAL ? "Manual" : "Hold - paused";
            } else {
                basket.status = "Locked - " + turretSub.getDiag();
            }
            bearingError = wrapDeg(outtakeUtil.getTurretAngleDeg() - turretSub.getCurrentAngleDeg());
        } else {
            basket.status = "Pinpoint " + odom.getStatus();
        }

        if (turretRequested && ENABLE_TURRET && turretSub.isReady()) {
            turretSub.update();
        }
    }

    private void handleDrive() {
        if (resetYawButton.pressed(gamepad1.options)) {
            imu.resetYaw();
            heading = 0;
            holdingHeading = false;
            headingPid.reset();
            turnReleaseTimer.reset();
        }
        if (fieldCentricButton.pressed(gamepad1.share)) fieldCentric = !fieldCentric;
        if (headingHoldButton.pressed(gamepad1.touchpad)) headingHoldEnabled = !headingHoldEnabled;

        shooterInhibited = gamepad1.left_trigger > TRIGGER_THRESHOLD;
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

        if (driverTurning || !headingHoldEnabled) {
            holdingHeading = false;
            headingPid.reset();
            turnReleaseTimer.reset();
        } else if (!holdingHeading && turnReleaseTimer.milliseconds() >= HEADING_HOLD_DELAY_MS) {
            holdingHeading = true;
            heldHeading = heading;
            headingPid.reset();
        }
        double holdSign = ROTATE_POSITIVE_IS_CLOCKWISE ? -1.0 : 1.0;

        if (holdingHeading) {
            headingPid.kP = HEADING_HOLD_KP;
            headingPid.kI = HEADING_HOLD_KI;
            headingPid.kD = HEADING_HOLD_KD;
            headingPid.outputLimit = HEADING_HOLD_MAX_TURN;
            double error = AngleUnit.normalizeRadians(heldHeading - heading);
            if (Math.abs(error) < Math.toRadians(HEADING_HOLD_DEADBAND_DEG)) {
                rotate = 0;
                headingPid.reset();
            } else {
                rotate = Range.clip(holdSign * headingPid.calculate(error, 0.0), -HEADING_HOLD_MAX_TURN, HEADING_HOLD_MAX_TURN);
            }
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
            double boost = Range.clip(NOMINAL_VOLTAGE / voltage, 1.0, DRIVE_MAX_VOLTAGE_BOOST);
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
        wantedRpm = outtakeLevel * OUTTAKE_RPM_STEP;

        // Preserve the previous no-vision L2 inhibit. L1/R1 select manual speed.
        if (shooterInhibited) {
            wantedPower = wantedRpm = 0;
            spinupTimer.reset();
        }

        if (Math.abs(wantedPower - spinupPower) > SPINUP_RESET_DELTA) {
            spinupPower = wantedPower;
            spinupTimer.reset();
        }

        if (logShotButton.pressed(gamepad2.x)) {
            telemetry.log().add(String.format(Locale.US,
                    "SHOT d=%.1f power=%.2f rpm=%.0f hood=%.2f volt=%.2f bearingError=%.1f",
                    goalDistanceIn, wantedPower, flywheel.getMeasuredRpm(),
                    positionUnghiServo, voltage, bearingError));
        }
    }

    private void updateVoltage() {
        if (voltageTimer.milliseconds() >= VOLTAGE_READ_INTERVAL_MS) {
            double v = batteryVoltage.getVoltage();
            voltage = validVoltage(v);
            voltageTimer.reset();
        }
    }

    private void setHood(double pos) {
        if (!ENABLE_UNGHI_SERVO || UnghiServo == null) return;
        pos = Range.clip(pos, ANGLE_MIN, ANGLE_MAX);
        if (Math.abs(pos - positionUnghiServo) > 0.004) {
            positionUnghiServo = pos;
            UnghiServo.setPosition(positionUnghiServo);
        }
    }

    private double distanceMm() {
        return senzorDistantaFata == null ? Double.NaN : senzorDistantaFata.getDistance(DistanceUnit.MM);
    }

    private void handleTransfer() {
        if (transferButton.pressed(gamepad1.a)) {
            transferMode = (transferMode == TransferMode.INTAKE) ? TransferMode.OFF : TransferMode.INTAKE;
        }
        if (transferReverseButton.pressed(gamepad1.y)) {
            transferMode = (transferMode == TransferMode.REVERSE) ? TransferMode.OFF : TransferMode.REVERSE;
        }

        if (transferMode == TransferMode.INTAKE) {
            distanta = distanceMm();
            if (intakeMonitor.stop(distanta, SENSOR_STOP_MM, SENSOR_CONFIRM_READS)) {
                transferMode = TransferMode.OFF;
                gamepad1.rumble(150);
            }
        } else {
            intakeMonitor.reset();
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

        if (ENABLE_UNGHI_SERVO && UnghiServo != null) {
            boolean up = unghiUpButton.pressed(gamepad1.dpad_up);
            boolean down = unghiDownButton.pressed(gamepad1.dpad_down);
            if (up || down) {
                double p = positionUnghiServo;
                if (up) p += ANGLE_STEP;
                if (down) p -= ANGLE_STEP;
                positionUnghiServo = Range.clip(p, ANGLE_MIN, ANGLE_MAX);
                UnghiServo.setPosition(positionUnghiServo);
            }
        } else {
            boolean up = unghiUpButton.pressed(gamepad1.dpad_up);
            boolean down = unghiDownButton.pressed(gamepad1.dpad_down);
            if (up || down) {
                if (up) pozitieServoRampa += 0.05;
                if (down) pozitieServoRampa -= 0.05;
                pozitieServoRampa = Range.clip(pozitieServoRampa, 0.0, 1.0);
                servoRampa.setPosition(pozitieServoRampa);
            }
        }
    }

    private void applyOutputs() {
        if (USE_RPM_CONTROL) {
            flywheel.loadGainsFromConfig();
            flywheel.setTargetRpm(wantedRpm);
            flywheel.update(voltage);
            sentPower = flywheel.getPower();
        } else {
            sentPower = Range.clip(wantedPower * NOMINAL_VOLTAGE / Math.max(voltage, 6.0), -1.0, 1.0);
            flywheel.setOpenLoop(sentPower);
            flywheel.update(voltage);
        }
        fata_transfer.setPower(vitezaTransferFata);
        spate_transfer.setPower(vitezaTransferSpate);
    }

    /**
     * Manual spin-up indication only. No turret position feedback. */
    private void updateFeedback() {
        boolean spunUp = USE_RPM_CONTROL
                ? wantedRpm > 0 && flywheel.isAtSpeed()
                : wantedPower > 0.01 && spinupTimer.milliseconds() >= SPINUP_MS;
        boolean ready = !shooterInhibited && spunUp;
        if (ready && !wasReady) gamepad1.rumble(200);
        if (ready != wasReady || !ledInit) {
            gamepad1.setLedColor(ready ? 0 : 1, ready ? 1 : 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
            ledInit = true;
        }
        wasReady = ready;
        setHubLed(ready ? 0x00FF00 : allianceColor());
    }

    private int allianceColor() {
        return "BLUE".equals(alliance) ? 0x0000FF : 0xFF0000;
    }

    /** Sets the hub LED(s). Only sends a command when the color changes (each send is a USB round trip). */
    private void setHubLed(int rgb) {
        if (!HUB_LED_STATUS || rgb == hubLedColor) return;
        hubLedColor = rgb;
        for (HubEnhancer hub : enhancedHubs) {
            hub.setLedColor((rgb >> 16) & 0xFF, (rgb >> 8) & 0xFF, rgb & 0xFF);
        }
    }

    private void sendTelemetry(YawPitchRollAngles a) {
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        telemetry.addData("Manual shooter ready (aim unverified)", wasReady);
        telemetry.addLine("======== POSITIONS ========");
        telemetry.addData("🟢 TURRET POS", turretStatus());
        telemetry.addData("🟡 RAMPA / MANUTA / UNGHI", "RAMPA=%.2f  MANUTA=%.2f  UNGHI=%s",
                pozitieServoRampa, pozitieServoManutaTransfer,
                ENABLE_UNGHI_SERVO ? String.format(Locale.US, "%.2f", positionUnghiServo) : "DISABLED");
        telemetry.addData("🔵 ROBOT POSE (IN, DEG)", odom.ready()
                ? String.format(Locale.US, "X=%.1f  Y=%.1f  H=%.0f deg", odom.getX(), odom.getY(), Math.toDegrees(odom.getHeading()))
                : odom.getStatus());
        telemetry.addData("🟣 HIVE AIM (IN, DEG)", "d=%.1f in  tgt=%.1f°  cur=%.1f°  (%s)  calc=%.0f rpm / hood=%.2f",
                goalDistanceIn, basket.bearing, basket.command, basket.status,
                outtakeUtil.getShooterTargetRpm(), outtakeUtil.getHoodTargetPosition());
        telemetry.addLine("===========================");
        telemetry.addData("Loop (ms)", "%.1f", loopMs);
        telemetry.addData("Battery (V)", "%.2f", voltage);
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Drive mode", (fieldCentric && !slowMode ? "FIELD-CENTRIC" : "ROBOT-CENTRIC") + (slowMode ? " (slow)" : ""));
        telemetry.addData("Heading hold", !headingHoldEnabled ? "disabled"
                : holdingHeading ? String.format(Locale.US, "%.1f deg", Math.toDegrees(heldHeading)) : "armed");

        telemetry.addData("Odom aim", basket.status);
        telemetry.addData("Bearing / command (+left deg)", "%.1f / %.1f", basket.bearing, basket.command);
        telemetry.addLine("D-pad U/D: ramp ±0.05 | D-pad L/R: turret ±0.05 (stiff) | R3: back to AUTO | Pad2 L1: pause | L2 inhibits shooter.");
        telemetry.addData("Goal distance (in)", "%.1f", goalDistanceIn);

        if (USE_RPM_CONTROL) {
            telemetry.addData("Outtake (RPM mode)", "%s  target %.0f  measured %.0f  power %.2f%s",
                    "MANUAL", wantedRpm, flywheel.getMeasuredRpm(), sentPower,
                    flywheel.hasEncoderFault() ? "  ENCODER FAULT" : "");
        } else {
            telemetry.addData("Outtake", "%s  set %.2f  sent %.2f", "MANUAL", wantedPower, sentPower);
            telemetry.addData("Outtake rpm (needs encoder)", "%.0f", flywheel.getMeasuredRpm());
        }
        if (currentTimer.milliseconds() >= 500) {
            shooterAmps = outtakeMotor.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS);
            currentTimer.reset();
        }
        telemetry.addData("Shooter current (A)", "%.2f", shooterAmps);
        telemetry.addData("Transfer", transferMode);
        if (intakeMonitor.fault) telemetry.addLine("Intake stopped: check distance sensor / settings");

        telemetry.addData("Unghi / Rampa / Manuta", "%.2f / %.2f / %.2f",
                positionUnghiServo, pozitieServoRampa, pozitieServoManutaTransfer);
        telemetry.addData("Turela", turretStatus());

        if (odom.ready()) telemetry.addData("Pinpoint velocity cm/s X/Y", "%.1f / %.1f", odom.vx(), odom.vy());
        telemetry.addData("Pinpoint pose (in, deg)", odom.ready()
                ? String.format(Locale.US, "%.1f, %.1f, %.0f (%s)", odom.getX(), odom.getY(),
                Math.toDegrees(odom.getHeading()), odom.getStatus())
                : odom.getStatus());
        telemetry.addData("Yaw / Pitch / Roll", "%.1f / %.1f / %.1f",
                a.getYaw(AngleUnit.DEGREES), a.getPitch(AngleUnit.DEGREES), a.getRoll(AngleUnit.DEGREES));
        telemetry.addData("Sent fwd/right/rot", "%.2f / %.2f / %.2f", sentForward, sentRight, sentRotate);
        telemetry.addData("Distanta sensor (last, mm)", "%.1f", distanta);
        telemetry.update();
    }
}