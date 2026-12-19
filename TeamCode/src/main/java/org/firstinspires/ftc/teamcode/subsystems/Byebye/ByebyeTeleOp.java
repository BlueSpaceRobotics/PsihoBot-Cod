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
import org.firstinspires.ftc.teamcode.util.HubEnhancer;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.subsystems.Byebye.ByebyeConfig.*;

@TeleOp(name = "Byebye")
public class ByebyeTeleOp extends OpMode {

    static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIR =
            RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD;
    static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIR =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

    static final int DIST_WINDOW = 5;   // samples in the distance median filter

    private enum TransferMode { OFF, INTAKE, REVERSE }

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
    private final ButtonEdge trimUpButton = new ButtonEdge();
    private final ButtonEdge trimDownButton = new ButtonEdge();
    private final ButtonEdge trimResetButton = new ButtonEdge();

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
    private GoalVision vision;
    private PinpointOdometry odom;

    private DcMotor spate_transfer;
    private DcMotor fata_transfer;
    private Servo UnghiServo;
    private Servo servoRampa;
    private Servo servoManutaTransfer;
    private Servo leftGearbox, rightGearbox;
    private double[] leftPoses, rightPoses;
    private TurretTracker tracker;
    private boolean turretRequested;
    private int trackedId = -1;
    private DistanceSensor senzorDistantaFata;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime turnReleaseTimer = new ElapsedTime();
    private final ElapsedTime spinupTimer = new ElapsedTime();
    private final ElapsedTime tagLostTimer = new ElapsedTime();

    private double heading = 0;
    private boolean fieldCentric = true;
    private boolean headingHoldEnabled = HEADING_HOLD_DEFAULT;
    private boolean holdingHeading = false;
    private double heldHeading = 0;
    private boolean slowMode = false;
    private boolean aimHeld = false;
    private boolean aimAssisting = false;
    private boolean aimSettled = false;   // inside the aim deadband (hysteresis latch)
    private boolean aimLocked = false;    // ready-to-shoot aim latch (hysteresis)
    private double yawRate = 0;
    private double sentForward = 0, sentRight = 0, sentRotate = 0;

    // Vision smoothing
    private boolean tagRecent = false;    // tag seen now or within TAG_LOST_HOLD_MS
    private double aimTx = 0;
    private final double[] distWindow = new double[DIST_WINDOW];
    private int distCount = 0, distIdx = 0;
    private double goalDistanceIn = Double.NaN;

    private int outtakeLevel = 0;
    private int trackedCell = -1;
    private boolean autoActive = false;
    private double autoPowerTrim = 0, autoRpmTrim = 0;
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
    public static double TAG_LOST_HOLD_MS = 250;        // chassis braking grace period only
    public static double ROBOT_AIM_KD = 0.05;           // gyro damping on auto-aim (raise if it wobbles, lower if sluggish)
    public static double ROBOT_AIM_MIN_TURN = 0.05;     // minimum turn power so the robot actually moves near the target
    public static double ROBOT_AIM_REENGAGE_DEG = 1.0;  // extra degrees beyond the deadband before aiming restarts
    public static double READY_AIM_EXIT_DEG = 3.0;      // ready light only drops once aim error exceeds this (> READY_AIM_TOLERANCE_DEG)

    // --- Live shot trim (gamepad 2 dpad up/down, Y resets) ---
    public static double AUTO_POWER_TRIM_STEP = 0.01;
    public static double AUTO_RPM_TRIM_STEP = 25;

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

        UnghiServo = hardwareMap.servo.get("Unghi_Servo");
        UnghiServo.setPosition(positionUnghiServo);
        servoRampa = hardwareMap.servo.get("servoRampa");
        servoRampa.setPosition(pozitieServoRampa);
        servoManutaTransfer = hardwareMap.servo.get("ServoManutaTransfer");
        servoManutaTransfer.setPosition(pozitieServoManutaTransfer);
        turretRequested = ENABLE_TURRET;
        if (turretRequested && TurretTracker.calibrated(LEFT_POSES)
                && TurretTracker.calibrated(RIGHT_POSES) && (TURRET_SIGN == 1 || TURRET_SIGN == -1)) {
            leftGearbox = hardwareMap.tryGet(Servo.class, LEFT_GEARBOX);
            rightGearbox = hardwareMap.tryGet(Servo.class, RIGHT_GEARBOX);
            if (leftGearbox != null && rightGearbox != null && leftGearbox != rightGearbox
                    && freeServo(leftGearbox) && freeServo(rightGearbox)
                    && !(leftGearbox.getController() == rightGearbox.getController()
                         && leftGearbox.getPortNumber() == rightGearbox.getPortNumber())) {
                leftPoses = LEFT_POSES.clone();
                rightPoses = RIGHT_POSES.clone();
                tracker = TurretTracker.smallWindow(TURRET_SIGN);
            }
        }

        senzorDistantaFata = hardwareMap.tryGet(DistanceSensor.class, "senzorDistanta");
        batteryVoltage = hardwareMap.voltageSensor.iterator().next();

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO_DIR, USB_DIR)));

        vision = new GoalVision(hardwareMap);
        vision.start();
        odom = new PinpointOdometry(hardwareMap);

        double v = batteryVoltage.getVoltage();
        voltage = validVoltage(v);
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        updateVoltage();
        YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();

        if (gamepad1.x) vision.setAlliance(GoalVision.Alliance.BLUE);
        if (gamepad1.b) vision.setAlliance(GoalVision.Alliance.RED);
        vision.update();
        setHubLed(allianceColor());

        telemetry.addData("Status", "Pick alliance (X = BLUE, B = RED), point robot forward, press START");
        telemetry.addData("Alliance", vision.getAlliance());
        telemetry.addData("Limelight", !vision.isConnected() ? "MISSING (name it 'limelight')"
                : vision.goalVisible ? String.format(Locale.US, "CELL %d seen (%d tags), tx %.1f, dist %s",
                vision.goalCell, vision.goalTagCount, vision.goalTx, distText())
                : "connected, no " + vision.getAlliance() + " tags");
        telemetry.addData("Tag IDs seen", vision.idsSeen);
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
        // Alliance selection finishes in init_loop. Require its tag before moving.
        if (tracker != null && !validTurretTag()) tracker = null;
        if (tracker != null) writeGearboxes();
        imu.resetYaw();
        loopTimer.reset();
        voltageTimer.reset();
        turnReleaseTimer.reset();
        spinupTimer.reset();
        tagLostTimer.reset();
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
        setHubLed(0x00FF00);   // back to the normal green
    }

    private boolean freeServo(Servo servo) {
        return servo != UnghiServo && servo != servoRampa && servo != servoManutaTransfer;
    }

    private boolean validTurretTag() {
        int first = vision.getAlliance() == GoalVision.Alliance.RED ? 30 : 38;
        return vision.selectedId() >= first && vision.selectedId() < first + 8;
    }

    private void writeGearboxes() {
        leftGearbox.setPosition(tracker.output(leftPoses));
        rightGearbox.setPosition(tracker.output(rightPoses));
    }

    private String turretStatus() {
        if (!turretRequested) return "chassis aim";
        if (tracker == null || !validTurretTag()) return "locked: check servo, limits, target ID";
        if (!ENABLE_TURRET || gamepad2.left_bumper || !vision.goalVisible) return "holding";
        return String.format(Locale.US, "ID %d cmd %.3f error %.1f", vision.selectedId(), tracker.position(), aimTx);
    }

    // Only chassis braking survives a dropout. Shot data requires a live range.
    private void updateVision() {
        vision.update();
        boolean live = vision.goalVisible && (!turretRequested || (tracker != null && validTurretTag()));
        if (live && (trackedCell != vision.goalCell || trackedId != vision.selectedId())) {
            distCount = distIdx = 0;
            goalDistanceIn = Double.NaN;
            aimSettled = aimLocked = false;
            trackedCell = vision.goalCell;
            trackedId = vision.selectedId();
        }
        if (live) tagLostTimer.reset();
        tagRecent = live || (trackedCell >= 0 && tagLostTimer.milliseconds() < TAG_LOST_HOLD_MS);
        if (!live || !vision.has3d) {
            goalDistanceIn = Double.NaN;
            distCount = distIdx = 0;
            aimLocked = false;
        }
        if (live) {
            aimTx = vision.goalTxFiltered - AIM_OFFSET_DEG;
            if (!Double.isNaN(vision.goalDistanceIn)) {
                distWindow[distIdx] = vision.goalDistanceIn;
                distIdx = (distIdx + 1) % DIST_WINDOW;
                if (distCount < DIST_WINDOW) distCount++;
                double med = median(distWindow, distCount);
                goalDistanceIn = Double.isNaN(goalDistanceIn)
                        ? med
                        : goalDistanceIn + DISTANCE_FILTER_ALPHA * (med - goalDistanceIn);
            }
        } else if (!tagRecent) {
            goalDistanceIn = Double.NaN;
            distCount = 0;
            distIdx = 0;
            aimTx = 0;
        }
    }

    private static double median(double[] w, int n) {
        double[] c = Arrays.copyOf(w, n);
        Arrays.sort(c);
        return (n % 2 == 1) ? c[n / 2] : 0.5 * (c[n / 2 - 1] + c[n / 2]);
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

        // Stays on through brief tag dropouts so heading hold doesn't grab the robot mid-aim.
        aimAssisting = !turretRequested && aimHeld && tagRecent && !driverTurning;
        if (tracker != null) {
            double before = tracker.position();
            double command = tracker.update(System.nanoTime() / 1000000L,
                    ENABLE_TURRET && !gamepad2.left_bumper && vision.goalVisible && validTurretTag(), aimTx);
            if (before != command) writeGearboxes();
        }

        if (driverTurning || !headingHoldEnabled || aimAssisting) {
            holdingHeading = false;
            turnReleaseTimer.reset();
        } else if (!holdingHeading && turnReleaseTimer.milliseconds() >= HEADING_HOLD_DELAY_MS) {
            holdingHeading = true;
            heldHeading = heading;
        }
        double holdSign = ROTATE_POSITIVE_IS_CLOCKWISE ? -1.0 : 1.0;
        double aimSign = -holdSign;
        if (holdingHeading) {
            double error = AngleUnit.normalizeRadians(heldHeading - heading);
            rotate = Math.abs(error) < Math.toRadians(HEADING_HOLD_DEADBAND_DEG)
                    ? 0
                    : Range.clip(holdSign * HEADING_HOLD_KP * error, -HEADING_HOLD_MAX_TURN, HEADING_HOLD_MAX_TURN);
        }
        if (aimAssisting) {
            // Gyro rate is only read while aiming (it's an extra I2C read).
            yawRate = imu.getRobotAngularVelocity(AngleUnit.RADIANS).zRotationRate;
            // Damping uses the same sign convention as the aim term, so it works for either
            // value of ROTATE_POSITIVE_IS_CLOCKWISE.
            double damping = aimSign * ROBOT_AIM_KD * yawRate;

            if (!vision.goalVisible) {
                // Tag dropped for a moment: don't chase stale data, just brake.
                rotate = Range.clip(damping, -ROBOT_AIM_MAX_TURN, ROBOT_AIM_MAX_TURN);
            } else {
                double absTx = Math.abs(aimTx);
                if (absTx < ROBOT_AIM_DEADBAND_DEG) aimSettled = true;
                else if (absTx > ROBOT_AIM_DEADBAND_DEG + ROBOT_AIM_REENGAGE_DEG) aimSettled = false;

                if (aimSettled) {
                    rotate = 0;
                } else {
                    double p = aimSign * ROBOT_AIM_KP * aimTx;
                    if (Math.abs(p) < ROBOT_AIM_MIN_TURN) p = Math.signum(p) * ROBOT_AIM_MIN_TURN;
                    rotate = Range.clip(p + damping, -ROBOT_AIM_MAX_TURN, ROBOT_AIM_MAX_TURN);
                }
            }
        } else {
            aimSettled = false;
            yawRate = 0;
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

        // Live shot trim on gamepad 2: D-pad up = shoot harder, down = softer, Y = reset.
        if (trimUpButton.pressed(gamepad2.dpad_up)) {
            autoPowerTrim += AUTO_POWER_TRIM_STEP;
            autoRpmTrim += AUTO_RPM_TRIM_STEP;
        }
        if (trimDownButton.pressed(gamepad2.dpad_down)) {
            autoPowerTrim -= AUTO_POWER_TRIM_STEP;
            autoRpmTrim -= AUTO_RPM_TRIM_STEP;
        }
        if (trimResetButton.pressed(gamepad2.y)) {
            autoPowerTrim = 0;
            autoRpmTrim = 0;
        }
        autoPowerTrim = Range.clip(autoPowerTrim, -0.3, 0.3);
        autoRpmTrim = Range.clip(autoRpmTrim, -600, 600);

        autoActive = aimHeld && (!turretRequested || (ENABLE_TURRET && !gamepad2.left_bumper && tracker != null && validTurretTag()))
                && ShotInterpolator.canUse(vision.goalVisible, vision.has3d, aimTx, goalDistanceIn, vision.goalDistanceIn);
        if (autoActive) {
            wantedPower = Range.clip(ShotInterpolator.powerFor(goalDistanceIn) + autoPowerTrim, 0, 1);
            wantedRpm = Math.max(0, ShotInterpolator.rpmFor(goalDistanceIn) + autoRpmTrim);
            setHood(ShotInterpolator.hoodFor(goalDistanceIn));
        } else if (aimHeld) {
            // Never substitute a stored manual preset for a lost target.
            wantedPower = wantedRpm = 0;
            spinupTimer.reset();
        }

        if (Math.abs(wantedPower - spinupPower) > SPINUP_RESET_DELTA) {
            spinupPower = wantedPower;
            spinupTimer.reset();
        }

        if (logShotButton.pressed(gamepad2.x)) {
            telemetry.log().add(String.format(Locale.US,
                    "SHOT d=%.1f power=%.2f trim=%+.2f rpm=%.0f hood=%.2f volt=%.2f tx=%.1f",
                    goalDistanceIn, wantedPower, autoPowerTrim, flywheel.getMeasuredRpm(),
                    positionUnghiServo, voltage, aimTx));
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
        if (transferButton.pressed(gamepad1.y)) {
            transferMode = (transferMode == TransferMode.INTAKE) ? TransferMode.OFF : TransferMode.INTAKE;
        }
        if (transferReverseButton.pressed(gamepad1.a)) {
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
     * Aim check with hysteresis: it takes READY_AIM_TOLERANCE_DEG to become aimed, but only
     * READY_AIM_EXIT_DEG (wider) to lose it, and a missing shot solution clears it.
     */
    private boolean isAimed() {
        if (!aimHeld) {
            aimLocked = false;
            return true;
        }
        if (!autoActive || !vision.goalVisible) { aimLocked = false; return false; }
        double e = Math.abs(aimTx);
        aimLocked = aimLocked ? e < READY_AIM_EXIT_DEG : e < READY_AIM_TOLERANCE_DEG;
        return aimLocked;
    }

    private void updateFeedback() {
        boolean spunUp = USE_RPM_CONTROL
                ? wantedRpm > 0 && flywheel.isAtSpeed()
                : wantedPower > 0.01 && spinupTimer.milliseconds() >= SPINUP_MS;
        boolean ready = isAimed() && spunUp;
        if (ready && !wasReady) gamepad1.rumble(200);
        if (ready != wasReady || !ledInit) {
            gamepad1.setLedColor(ready ? 0 : 1, ready ? 1 : 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
            ledInit = true;
        }
        wasReady = ready;
        setHubLed(ready ? 0x00FF00 : allianceColor());
    }

    private int allianceColor() {
        return vision.getAlliance() == GoalVision.Alliance.BLUE ? 0x0000FF : 0xFF0000;
    }

    /** Sets the hub LED(s). Only sends a command when the color changes (each send is a USB round trip). */
    private void setHubLed(int rgb) {
        if (!HUB_LED_STATUS || rgb == hubLedColor) return;
        hubLedColor = rgb;
        for (HubEnhancer hub : enhancedHubs) {
            hub.setLedColor((rgb >> 16) & 0xFF, (rgb >> 8) & 0xFF, rgb & 0xFF);
        }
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
                : aimAssisting ? String.format(Locale.US, "%s, tx %.1f, rate %.2f",
                aimSettled ? "settled" : vision.goalVisible ? "turning" : "tag dropout (braking)", aimTx, yawRate)
                : vision.goalVisible ? "tag seen" : "searching for tags");
        telemetry.addData("Limelight", !vision.isConnected() ? "MISSING"
                : vision.goalVisible ? String.format(Locale.US, "CELL %d (%d tags) dist %s",
                vision.goalCell, vision.goalTagCount, distText()) : "no alliance tags");
        telemetry.addData("Tag IDs seen", vision.idsSeen);
        telemetry.addData("Goal distance (in)", "%.1f", goalDistanceIn);
        telemetry.addData("Shot trim (pad2 dpad, Y=reset)", "%+.2f power / %+.0f rpm", autoPowerTrim, autoRpmTrim);

        if (USE_RPM_CONTROL) {
            telemetry.addData("Outtake (RPM mode)", "%s  target %.0f  measured %.0f  power %.2f%s",
                    autoActive ? "AUTO" : "MANUAL", wantedRpm, flywheel.getMeasuredRpm(), sentPower,
                    flywheel.hasEncoderFault() ? "  ENCODER FAULT" : "");
        } else {
            telemetry.addData("Outtake", "%s  set %.2f  sent %.2f", autoActive ? "AUTO" : "MANUAL", wantedPower, sentPower);
            telemetry.addData("Outtake rpm (needs encoder)", "%.0f", flywheel.getMeasuredRpm());
        }
        if (currentTimer.milliseconds() >= 500) {
            shooterAmps = outtakeMotor.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS);
            currentTimer.reset();
        }
        telemetry.addData("Shooter current (A)", "%.2f", shooterAmps);
        telemetry.addData("Transfer", transferMode);
        if (intakeMonitor.fault) telemetry.addLine("Intake stopped: check distance sensor / settings");
        telemetry.addData("Vision", vision.frameStatus);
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