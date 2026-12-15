package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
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

@TeleOp(name = "Byebye (old)")
public class ByebyeOld extends OpMode {

    // =====================================================================
    //  TUNING  (everything you may want to change lives here)
    // =====================================================================

    // --- Hub orientation: hub on its edge, USB ports UP. If Pitch/Roll aren't ~0 at rest, try the next LOGO direction.
    static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIR =
            RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD;
    static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIR =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

    // --- Drive
    static final double STICK_DEADZONE = 0.08;
    static final double TRIGGER_THRESHOLD = 0.5;
    static final double DRIVE_EXPO = 1.5;        // 1.0 = linear, higher = finer control at low stick
    static final double TURN_EXPO = 1.5;
    static final double SLOW_MODE_SCALE = 0.4;   // hold gamepad1 left trigger

    // --- Heading hold (off by default; toggle with gamepad1 touchpad)
    static final boolean HEADING_HOLD_DEFAULT = false;
    static final double HEADING_HOLD_KP = 1.2;
    static final double HEADING_HOLD_MAX_TURN = 0.4;
    static final double HEADING_HOLD_DEADBAND = Math.toRadians(1.0);
    static final long HEADING_HOLD_DELAY_MS = 250;
    // If the robot spins AWAY from the held heading, flip this to +1.
    // (FTC yaw is counter-clockwise positive; positive rotate is assumed clockwise.)
    static final double HEADING_HOLD_SIGN = -1.0;

    // --- Outtake
    static final double REFERENCE_VOLTAGE = 12.0;  // open-loop power means "power at this voltage"
    static final long VOLTAGE_READ_MS = 250;
    static final double OUTTAKE_STEP = 0.05;
    static final int OUTTAKE_MAX_LEVEL = 20;       // level * STEP => -1.0 .. 1.0
    // Closed-loop velocity control (needs the outtake encoder plugged in). Leave false until tuned.
    static final boolean OUTTAKE_CLOSED_LOOP = false;
    static final double OUTTAKE_TICKS_PER_REV = 28;   // 6000 rpm goBILDA/YellowJacket = 28
    static final double OUTTAKE_MAX_RPM = 6000;

    // --- Transfer
    static final double INTAKE_FRONT = -1.0, INTAKE_BACK = -1.0;
    static final double REVERSE_FRONT = 0.5, REVERSE_BACK = 1.0;
    static final double SENSOR_STOP_MM = 20;
    static final int SENSOR_CONFIRM_READS = 2;     // consecutive close reads before stopping

    // --- Servos
    static final double RAMP_POS_A = 0.2, RAMP_POS_B = 0.4;      // starts at A
    static final double MANUTA_POS_A = 0.4, MANUTA_POS_B = 0.2;  // starts at A
    static final double ANGLE_START = 0.6, ANGLE_STEP = 0.02, ANGLE_MIN = 0.0, ANGLE_MAX = 1.0;

    // =====================================================================
    //  STATE
    // =====================================================================

    private enum TransferMode { OFF, INTAKE, REVERSE }

    /** Rising-edge detector: pressed() is true for exactly one loop per press. */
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
    private final ButtonEdge transferButton = new ButtonEdge();       // Y
    private final ButtonEdge transferReverseButton = new ButtonEdge(); // A
    private final ButtonEdge rampaButton = new ButtonEdge();          // X
    private final ButtonEdge manutaButton = new ButtonEdge();         // B
    private final ButtonEdge unghiUpButton = new ButtonEdge();        // D-pad up
    private final ButtonEdge unghiDownButton = new ButtonEdge();      // D-pad down

    private final MecanumDrivePetru drive = new MecanumDrivePetru();
    private List<LynxModule> hubs;
    private IMU imu;
    private VoltageSensor batteryVoltage;

    private DcMotorEx outtakeMotor;
    private DcMotor spate_transfer;
    private DcMotor fata_transfer;
    private Servo UnghiServo;
    private Servo servoRampa;
    private Servo servoManutaTransfer;
    private DistanceSensor senzorDistantaFata;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime turnReleaseTimer = new ElapsedTime();

    // Drive
    private double heading = 0;                 // radians, read once per loop
    private boolean fieldCentric = true;
    private boolean headingHoldEnabled = HEADING_HOLD_DEFAULT;
    private boolean holdingHeading = false;
    private double heldHeading = 0;
    private boolean slowMode = false;
    private double sentForward = 0, sentRight = 0;

    // Outtake
    private int outtakeLevel = 0;
    private double velocityOuttake = 0;
    private double outtakePower = 0;
    private double voltage = REFERENCE_VOLTAGE;

    // Transfer
    private TransferMode transferMode = TransferMode.OFF;
    private double vitezaTransferFata = 0;
    private double vitezaTransferSpate = 0;
    private double distanta = Double.NaN;
    private int closeReads = 0;

    // Servos
    private boolean rampaToggled = false;
    private boolean manutaToggled = false;
    private double pozitieServoRampa = RAMP_POS_A;
    private double pozitieServoManutaTransfer = MANUTA_POS_A;
    private double positionUnghiServo = ANGLE_START;

    // =====================================================================
    //  LIFECYCLE
    // =====================================================================

    @Override
    public void init() {
        // One bulk read per loop instead of one per sensor/encoder call
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        telemetry.setMsTransmissionInterval(100);

        drive.init(hardwareMap);

        outtakeMotor = hardwareMap.get(DcMotorEx.class, "outtake");
        outtakeMotor.setMode(OUTTAKE_CLOSED_LOOP
                ? DcMotor.RunMode.RUN_USING_ENCODER
                : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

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

        senzorDistantaFata = hardwareMap.get(DistanceSensor.class, "senzorDistanta");
        batteryVoltage = hardwareMap.voltageSensor.iterator().next();

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO_DIR, USB_DIR)));

        double v = batteryVoltage.getVoltage();
        if (v > 1) voltage = v;
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        updateVoltage();
        YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();

        telemetry.addData("Status", "Ready. Point robot forward, then press START");
        telemetry.addData("Yaw / Pitch / Roll", "%.1f / %.1f / %.1f",
                a.getYaw(AngleUnit.DEGREES), a.getPitch(AngleUnit.DEGREES), a.getRoll(AngleUnit.DEGREES));
        telemetry.addData("Distance sensor (mm)", "%.1f", senzorDistantaFata.getDistance(DistanceUnit.MM));
        telemetry.addData("Battery (V)", "%.2f", voltage);
        telemetry.update();
    }

    @Override
    public void start() {
        // Robot must be pointing "forward" when you press Start
        imu.resetYaw();
        loopTimer.reset();
        voltageTimer.reset();
        turnReleaseTimer.reset();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        // IMU is read ONCE per loop and shared by drive + telemetry
        YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
        heading = angles.getYaw(AngleUnit.RADIANS);

        updateVoltage();
        handleDrive();
        handleOuttake();
        handleTransfer();
        handleServos();
        applyMotorOutputs();
        sendTelemetry(angles);
    }

    @Override
    public void stop() {
        drive.drive(0, 0, 0);
        outtakeMotor.setPower(0);
        fata_transfer.setPower(0);
        spate_transfer.setPower(0);
    }

    // =====================================================================
    //  DRIVE
    // =====================================================================

    private void handleDrive() {
        if (resetYawButton.pressed(gamepad1.options)) {
            imu.resetYaw();
            heading = 0;
            holdingHeading = false;
            turnReleaseTimer.reset();
        }
        if (fieldCentricButton.pressed(gamepad1.share)) fieldCentric = !fieldCentric;
        if (headingHoldButton.pressed(gamepad1.touchpad)) headingHoldEnabled = !headingHoldEnabled;

        slowMode = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        double scale = slowMode ? SLOW_MODE_SCALE : 1.0;

        // Radial deadzone + expo on the translation stick (keeps direction accurate at low input)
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

        // Rotation stick: deadzone + expo
        double rawTurn = gamepad1.right_stick_x;
        boolean driverTurning = Math.abs(rawTurn) >= STICK_DEADZONE;
        double rotate = 0;
        if (driverTurning) {
            double scaled = Math.min(1.0, (Math.abs(rawTurn) - STICK_DEADZONE) / (1.0 - STICK_DEADZONE));
            rotate = Math.signum(rawTurn) * Math.pow(scaled, TURN_EXPO) * scale;
        }

        // Heading hold: lock the heading shortly after the driver releases the turn stick
        if (driverTurning || !headingHoldEnabled) {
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
                    : Range.clip(HEADING_HOLD_SIGN * HEADING_HOLD_KP * error,
                    -HEADING_HOLD_MAX_TURN, HEADING_HOLD_MAX_TURN);
        }

        // Right trigger = momentary robot-centric override (for testing)
        if (!fieldCentric || gamepad1.right_trigger > TRIGGER_THRESHOLD) {
            sentForward = forward;
            sentRight = right;
        } else {
            // Same rotation as the old atan2/hypot version, without the trig overhead
            double c = Math.cos(heading), s = Math.sin(heading);
            sentRight = right * c + forward * s;
            sentForward = -right * s + forward * c;
        }
        drive.drive(sentForward, sentRight, rotate);
    }

    // =====================================================================
    //  OUTTAKE
    // =====================================================================

    private void handleOuttake() {
        if (rightBumperButton.pressed(gamepad1.right_bumper)) outtakeLevel++;
        if (leftBumperButton.pressed(gamepad1.left_bumper)) outtakeLevel--;
        outtakeLevel = Range.clip(outtakeLevel, -OUTTAKE_MAX_LEVEL, OUTTAKE_MAX_LEVEL);
        velocityOuttake = outtakeLevel * OUTTAKE_STEP;   // integer level => no float drift
    }

    private void updateVoltage() {
        // getVoltage() is its own hub call, so it is throttled
        if (voltageTimer.milliseconds() >= VOLTAGE_READ_MS) {
            double v = batteryVoltage.getVoltage();
            if (v > 1) voltage = v;
            voltageTimer.reset();
        }
    }

    // =====================================================================
    //  TRANSFER
    // =====================================================================

    private void handleTransfer() {
        if (transferButton.pressed(gamepad1.y)) {
            transferMode = (transferMode == TransferMode.INTAKE) ? TransferMode.OFF : TransferMode.INTAKE;
        }
        if (transferReverseButton.pressed(gamepad1.a)) {
            transferMode = (transferMode == TransferMode.REVERSE) ? TransferMode.OFF : TransferMode.REVERSE;
        }

        // The distance sensor is an I2C read, so it is only polled while intaking.
        // It never interferes with REVERSE (feeding the outtake).
        if (transferMode == TransferMode.INTAKE) {
            distanta = senzorDistantaFata.getDistance(DistanceUnit.MM);
            if (!Double.isNaN(distanta) && distanta < SENSOR_STOP_MM) {
                if (++closeReads >= SENSOR_CONFIRM_READS) {
                    transferMode = TransferMode.OFF;
                    closeReads = 0;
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

    // =====================================================================
    //  SERVOS  (written only when they actually change)
    // =====================================================================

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
        if (up || down) {
            if (up) positionUnghiServo += ANGLE_STEP;
            if (down) positionUnghiServo -= ANGLE_STEP;
            positionUnghiServo = Range.clip(positionUnghiServo, ANGLE_MIN, ANGLE_MAX);
            UnghiServo.setPosition(positionUnghiServo);
        }
    }

    // =====================================================================
    //  OUTPUTS
    // =====================================================================

    private void applyMotorOutputs() {
        if (OUTTAKE_CLOSED_LOOP) {
            double targetRpm = velocityOuttake * OUTTAKE_MAX_RPM;
            outtakeMotor.setVelocity(targetRpm * OUTTAKE_TICKS_PER_REV / 60.0);
            outtakePower = velocityOuttake;
        } else {
            // Scale by battery voltage so shots stay consistent as the battery drains
            outtakePower = Range.clip(velocityOuttake * REFERENCE_VOLTAGE / voltage, -1.0, 1.0);
            outtakeMotor.setPower(outtakePower);
        }
        fata_transfer.setPower(vitezaTransferFata);
        spate_transfer.setPower(vitezaTransferSpate);
    }

    // =====================================================================
    //  TELEMETRY
    // =====================================================================

    private void sendTelemetry(YawPitchRollAngles a) {
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        double outtakeRpm = outtakeMotor.getVelocity() * 60.0 / OUTTAKE_TICKS_PER_REV;

        telemetry.addData("Loop (ms)", "%.1f", loopMs);
        telemetry.addData("Battery (V)", "%.2f", voltage);
        telemetry.addData("Drive mode", (fieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC") + (slowMode ? " (slow)" : ""));
        telemetry.addData("Heading hold", !headingHoldEnabled ? "disabled"
                : holdingHeading ? String.format("%.1f deg", Math.toDegrees(heldHeading)) : "armed");
        telemetry.addData("Yaw / Pitch / Roll", "%.1f / %.1f / %.1f",
                a.getYaw(AngleUnit.DEGREES), a.getPitch(AngleUnit.DEGREES), a.getRoll(AngleUnit.DEGREES));
        telemetry.addData("Sent fwd/right", "%.2f / %.2f", sentForward, sentRight);

        telemetry.addData("Outtake level / setting", "%d / %.2f", outtakeLevel, velocityOuttake);
        telemetry.addData("Outtake power", "%.2f", outtakePower);
        telemetry.addData("Outtake RPM", "%.0f", outtakeRpm);

        telemetry.addData("Transfer mode", transferMode);
        telemetry.addData("Transfer fata/spate", "%.2f / %.2f", vitezaTransferFata, vitezaTransferSpate);
        telemetry.addData("Distanta (last read, mm)", "%.1f", distanta);

        telemetry.addData("Servo Rampa", pozitieServoRampa);
        telemetry.addData("Servo Manuta Transfer", pozitieServoManutaTransfer);
        telemetry.addData("Unghi Servo", "%.2f", positionUnghiServo);
        telemetry.update();
    }
}