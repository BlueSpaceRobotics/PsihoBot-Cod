package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.ByebyeConfig;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.GoalVision;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.PinpointOdometry;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.ShootingMechanism;
import org.firstinspires.ftc.teamcode.subsystems.Byebye.ShotInterpolator;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrivePetru;

import java.util.List;
import java.util.Locale;

/*
 * Init:     X = BLUE, B = RED
 *
 * gamepad1: stick stânga = deplasare, stick dreapta = rotire
 *           LT = auto-aim + auto RPM/hood, RT = slow (robot-centric)
 *           RB / LB = RPM +/-, dpad sus / jos = hood +/-
 *           Y = intake, A = reverse, X = rampă, B = mânuță
 *           D-pad stânga/dreapta = unghi turelă, sus/jos = unghi lansare (hood)
 *           options = reset yaw, share = field-centric, touchpad = heading hold
 * gamepad2: A = pornește/oprește flywheel-ul, RT = feed doar când READY, X = log
 */
@TeleOp(name = "Byebye")
public class ByebyeTeleOp extends OpMode {

    // +1 dacă rotate pozitiv înseamnă rotire în sensul acelor de ceasornic
    private static final double TURN_SIGN = ByebyeConfig.ROTATE_POSITIVE_IS_CLOCKWISE ? 1.0 : -1.0;

    private final MecanumDrivePetru drive = new MecanumDrivePetru();
    private ShootingMechanism shoot;
    private GoalVision vision;
    private PinpointOdometry odom;
    private IMU imu;
    private List<LynxModule> hubs;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime turnReleaseTimer = new ElapsedTime();

    // Deplasare
    private YawPitchRollAngles angles;
    private double heading;
    private boolean fieldCentric = true;
    private boolean headingHoldEnabled = ByebyeConfig.HEADING_HOLD_DEFAULT;
    private boolean holdingHeading, aimHeld, aimAssisting, slowMode;
    private double heldHeading;
    private double sentForward, sentRight, sentRotate;

    // Aruncare
    private double goalDistanceIn = Double.NaN;
    private double autoDistanceIn = Double.NaN; // ultima distanță validă cât timp LT e ținut
    private double manualRpm = ByebyeConfig.OUTTAKE_DEFAULT_RPM;
    private double wantedRpm;
    private boolean flywheelEnabled;
    private boolean ready;

    // Transfer
    private ShootingMechanism.TransferMode transfer = ShootingMechanism.TransferMode.OFF;
    private double sensorMm = Double.NaN;
    private int closeReads;

    // Se execută o singură dată la INIT: configurează hardware-ul
    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        telemetry.setMsTransmissionInterval(100);

        drive.init(hardwareMap);
        shoot = new ShootingMechanism(hardwareMap);
        imu = hardwareMap.get(IMU.class, ByebyeConfig.IMU);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        vision = new GoalVision(hardwareMap);
        vision.start();
        odom = new PinpointOdometry(hardwareMap);
    }

    // Se repetă până la START: alegerea alianței și verificări înainte de meci
    @Override
    public void init_loop() {
        clearCache();
        if (gamepad1.x) vision.setAlliance(GoalVision.Alliance.BLUE);
        if (gamepad1.b) vision.setAlliance(GoalVision.Alliance.RED);
        vision.update();

        boolean red = isRed();
        YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();

        telemetry.addData("Status", "Pick alliance (X = BLUE, B = RED), point robot forward, press START");
        telemetry.addData("Alliance", vision.getAlliance());
        telemetry.addData("Start pose (in, deg)", "%.1f, %.1f, %.1f",
                ByebyeConfig.startX(red), ByebyeConfig.startY(red), ByebyeConfig.startHeadingDeg(red));
        telemetry.addData("Limelight", limelightStatus());
        telemetry.addData("Tag IDs seen", vision.idsSeen);
        telemetry.addData("Pinpoint", odom.getStatus());
        telemetry.addData("Turela", turretStatus());
        telemetry.addData("Yaw / Pitch / Roll", orientation(a));
        telemetry.addData("Distance sensor (mm)", "%.1f", shoot.getDistanceMm());
        telemetry.addData("Battery (V)", "%.2f", shoot.getVoltage());
        telemetry.update();
    }

    // La START: resetează orientarea, poza de pornire și cronometrele
    @Override
    public void start() {
        boolean red = isRed();
        imu.resetYaw();
        odom.setPose(ByebyeConfig.startX(red), ByebyeConfig.startY(red),
                Math.toRadians(ByebyeConfig.startHeadingDeg(red)));
        loopTimer.reset();
        turnReleaseTimer.reset();

        gamepad1.resetEdgeDetection(); // ignoră butoanele apăsate în init
        gamepad2.resetEdgeDetection();
        setLed(false);

        telemetry.log().add(fmt("Alliance %s, start %.1f, %.1f, %.1f deg", vision.getAlliance(),
                ByebyeConfig.startX(red), ByebyeConfig.startY(red), ByebyeConfig.startHeadingDeg(red)));
    }

    // Bucla principală: citește senzorii, aplică comenzile, afișează starea
    @Override
    public void loop() {
        clearCache();
        angles = imu.getRobotYawPitchRollAngles();
        heading = angles.getYaw(AngleUnit.RADIANS);
        aimHeld = gamepad1.left_trigger > ByebyeConfig.TRIGGER_THRESHOLD;
        slowMode = gamepad1.right_trigger > ByebyeConfig.TRIGGER_THRESHOLD;

        odom.update();
        updateVision();
        updateDrive();
        updateShooter();
        updateTransfer();
        updateServos();
        shoot.update();
        updateFeedback();
        sendTelemetry();
    }

    // Oprește toate mecanismele
    @Override
    public void stop() {
        drive.drive(0, 0, 0);
        shoot.stop();
        vision.stop();
    }

    // ---------- Vedere ----------

    // Filtrează distanța până la țintă ca să nu sară de la un cadru la altul
    private void updateVision() {
        vision.update();
        if (!vision.goalVisible) {
            goalDistanceIn = Double.NaN;
        } else if (!Double.isNaN(vision.goalDistanceIn)) {
            goalDistanceIn = Double.isNaN(goalDistanceIn)
                    ? vision.goalDistanceIn
                    : goalDistanceIn + ByebyeConfig.DISTANCE_FILTER_ALPHA * (vision.goalDistanceIn - goalDistanceIn);
        }
    }

    // ---------- Deplasare ----------

    // Deplasare și rotire din joystick-uri
    private void updateDrive() {
        if (gamepad1.optionsWasPressed()) {
            imu.resetYaw();
            heading = 0;
            holdingHeading = false;
            turnReleaseTimer.reset();
        }
        if (gamepad1.shareWasPressed()) fieldCentric = !fieldCentric;
        if (gamepad1.touchpadWasPressed()) headingHoldEnabled = !headingHoldEnabled;

        double scale = slowMode ? ByebyeConfig.SLOW_MODE_SCALE : 1.0;

        double x = gamepad1.left_stick_x;
        double y = -gamepad1.left_stick_y;
        double magnitude = Math.hypot(x, y);
        // Curba se aplică pe lungimea vectorului, deci direcția stick-ului se păstrează
        double k = magnitude > 0 ? shape(magnitude, ByebyeConfig.DRIVE_POWER_EXPO) * scale / magnitude : 0;
        double forward = y * k;
        double right = x * k;

        // Field-centric: rotește comanda cu heading-ul robotului,
        // ca "înainte" pe stick să fie mereu aceeași direcție pe teren
        if (fieldCentric && !slowMode) {
            double cos = Math.cos(heading), sin = Math.sin(heading);
            double fieldRight = right * cos + forward * sin;
            forward = forward * cos - right * sin;
            right = fieldRight;
        }

        setDrivePower(forward, right, turnPower(scale));
    }

    // Alege comanda de rotire. Prioritate: șofer > auto-aim > heading hold
    private double turnPower(double scale) {
        double stick = gamepad1.right_stick_x;
        boolean driverTurning = Math.abs(stick) >= ByebyeConfig.TELEOP_STICK_DEADZONE;
        aimAssisting = aimHeld && vision.goalVisible && !driverTurning;

        if (driverTurning || aimAssisting || !headingHoldEnabled) {
            holdingHeading = false;
            turnReleaseTimer.reset();
            if (aimAssisting) {
                return correction(vision.goalTxFiltered, ByebyeConfig.ROBOT_AIM_DEADBAND_DEG,
                        TURN_SIGN * ByebyeConfig.ROBOT_AIM_KP, ByebyeConfig.ROBOT_AIM_MAX_TURN);
            }
            return Math.signum(stick) * shape(Math.abs(stick), ByebyeConfig.TURN_POWER_EXPO) * scale;
        }

        // După ce șoferul dă drumul la stick, așteaptă puțin să se oprească
        // rotația, apoi memorează direcția de menținut
        if (!holdingHeading && turnReleaseTimer.milliseconds() >= ByebyeConfig.HEADING_HOLD_DELAY_MS) {
            holdingHeading = true;
            heldHeading = heading;
        }
        if (!holdingHeading) return 0;

        return correction(AngleUnit.normalizeRadians(heldHeading - heading),
                Math.toRadians(ByebyeConfig.HEADING_HOLD_DEADBAND_DEG),
                -TURN_SIGN * ByebyeConfig.HEADING_HOLD_KP, ByebyeConfig.HEADING_HOLD_MAX_TURN);
    }

    // Deadzone + curbă exponențială, rezultat în [0, 1]
    private static double shape(double value, double expo) {
        double deadzone = ByebyeConfig.TELEOP_STICK_DEADZONE;
        if (value <= deadzone) return 0;
        return Math.pow(Math.min(1.0, (value - deadzone) / (1.0 - deadzone)), expo);
    }

    // Controller P cu deadband și limită
    private static double correction(double error, double deadband, double kp, double max) {
        return Math.abs(error) < deadband ? 0 : Range.clip(kp * error, -max, max);
    }

    // Compensează bateria slabă și trimite puterile la motoare
    private void setDrivePower(double forward, double right, double rotate) {
        double boost = 1.0;
        if (ByebyeConfig.DRIVE_VOLTAGE_COMP) {
            double voltage = Math.max(shoot.getVoltage(), ByebyeConfig.MIN_VOLTAGE_FOR_COMP);
            boost = Range.clip(ByebyeConfig.NOMINAL_VOLTAGE / voltage, 1.0, ByebyeConfig.DRIVE_MAX_VOLTAGE_BOOST);
        }
        double largest = Math.max(Math.abs(rotate), Math.max(Math.abs(forward), Math.abs(right)));
        boost /= Math.max(1.0, largest * boost); // nu depășim 1.0

        sentForward = forward;
        sentRight = right;
        sentRotate = rotate;
        drive.drive(forward * boost, right * boost, rotate * boost);
    }

    // ---------- Aruncare ----------

    // RPM manual din bumpere; cu LT ținut, RPM și hood se calculează din distanță
    private void updateShooter() {
        if (gamepad2.aWasPressed()) flywheelEnabled = !flywheelEnabled;
        if (gamepad1.rightBumperWasPressed()) changeManualRpm(ByebyeConfig.OUTTAKE_RPM_STEP);
        if (gamepad1.leftBumperWasPressed()) changeManualRpm(-ByebyeConfig.OUTTAKE_RPM_STEP);

        // Dacă ținta dispare cât timp LT e ținut, păstrăm ultima distanță validă
        if (!aimHeld) autoDistanceIn = Double.NaN;
        else if (!Double.isNaN(goalDistanceIn)) autoDistanceIn = goalDistanceIn;

        wantedRpm = flywheelEnabled ? manualRpm : 0.0;
        if (isAuto()) {
            wantedRpm = ShotInterpolator.rpmFor(autoDistanceIn);
            shoot.setHood(ShotInterpolator.hoodFor(autoDistanceIn));
        }
        shoot.setTargetRpm(wantedRpm);

        if (gamepad2.xWasPressed()) {
            telemetry.log().add(fmt("SHOT d=%.1f targetRpm=%.0f measuredRpm=%.0f hood=%.2f ready=%s",
                    goalDistanceIn, wantedRpm, shoot.getMeasuredRpm(), shoot.getHood(), ready));
        }
    }

    private void changeManualRpm(double delta) {
        manualRpm = Range.clip(manualRpm + delta, 0.0, ByebyeConfig.LAUNCHER_MAX_RPM);
    }

    // Auto = avem o distanță validă de când e ținut LT
    private boolean isAuto() {
        return !Double.isNaN(autoDistanceIn);
    }

    // ---------- Transfer & servo ----------

    // Y pornește/oprește intake-ul, A pornește/oprește reverse-ul
    private void updateTransfer() {
        // Feed-ul spre coș are prioritate și ocolește oprirea senzorului, dar numai când e READY.
        if (gamepad2.right_trigger > ByebyeConfig.TRIGGER_THRESHOLD) {
            closeReads = 0;
            shoot.setTransferMode(ready && wantedRpm > 1.0 ? ShootingMechanism.TransferMode.FEED
                    : ShootingMechanism.TransferMode.OFF);
            return;
        }

        if (gamepad1.yWasPressed()) toggleTransfer(ShootingMechanism.TransferMode.INTAKE);
        if (gamepad1.aWasPressed()) toggleTransfer(ShootingMechanism.TransferMode.REVERSE);
        stopIntakeWhenLoaded();
        shoot.setTransferMode(transfer);
    }

    // A doua apăsare pe același mod îl oprește
    private void toggleTransfer(ShootingMechanism.TransferMode mode) {
        transfer = transfer == mode ? ShootingMechanism.TransferMode.OFF : mode;
    }

    // Oprește intake-ul când senzorul vede piesa de mai multe ori la rând,
    // ca să ignore citirile false
    private void stopIntakeWhenLoaded() {
        if (transfer != ShootingMechanism.TransferMode.INTAKE) {
            closeReads = 0;
            return;
        }
        sensorMm = shoot.getDistanceMm();
        if (!ByebyeConfig.TRANSFER_SENSOR_AUTO_STOP) {
            closeReads = 0;
            return;
        }
        boolean close = sensorMm < ByebyeConfig.SENSOR_STOP_MM; // false și pentru NaN
        closeReads = close ? closeReads + 1 : 0;

        if (close && closeReads >= ByebyeConfig.SENSOR_CONFIRM_READS) {
            transfer = ShootingMechanism.TransferMode.OFF;
            closeReads = 0;
            gamepad1.rumble(150);
        }
    }

    // Rampă, mânuță, unicul servo al turelei și unghiul de lansare (hood)
    private void updateServos() {
        if (gamepad1.xWasPressed()) shoot.toggleRamp();
        if (gamepad1.bWasPressed()) shoot.toggleHand();

        if (gamepad1.dpadLeftWasPressed()) shoot.adjustTurret(-ByebyeConfig.TURELA_STEP);
        if (gamepad1.dpadRightWasPressed()) shoot.adjustTurret(ByebyeConfig.TURELA_STEP);

        boolean up = gamepad1.dpadUpWasPressed();
        boolean down = gamepad1.dpadDownWasPressed();
        if (isAuto()) return; // în auto, hood-ul e controlat de distanță
        if (up) shoot.adjustHood(ByebyeConfig.ANGLE_STEP);
        if (down) shoot.adjustHood(-ByebyeConfig.ANGLE_STEP);
    }

    // ---------- Feedback și telemetrie ----------

    // Gata de tragere = flywheel la turație și, cu LT ținut, robot aliniat.
    // LED verde + vibrație când devine gata, LED roșu altfel
    private void updateFeedback() {
        boolean aimed = !aimHeld || (vision.goalVisible
                && Math.abs(vision.goalTxFiltered) < ByebyeConfig.READY_AIM_TOLERANCE_DEG);
        boolean nowReady = wantedRpm > 1.0 && shoot.isAtSpeed() && aimed;

        if (nowReady != ready) {
            setLed(nowReady);
            if (nowReady) gamepad1.rumble(200);
        }
        ready = nowReady;
    }

    private void setLed(boolean green) {
        gamepad1.setLedColor(green ? 0 : 1, green ? 1 : 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
    }

    private void sendTelemetry() {
        telemetry.addData("READY TO SHOOT", ready);
        telemetry.addData("Loop (ms)", "%.1f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.addData("Battery (V)", "%.2f", shoot.getVoltage());
        telemetry.addData("Alliance", vision.getAlliance());

        telemetry.addData("Drive mode", (fieldCentric && !slowMode ? "FIELD-CENTRIC" : "ROBOT-CENTRIC")
                + (slowMode ? " (slow)" : ""));
        telemetry.addData("Heading hold", !headingHoldEnabled ? "disabled"
                : holdingHeading ? fmt("%.1f deg", Math.toDegrees(heldHeading)) : "armed");
        telemetry.addData("Sent fwd/right/rot", "%.2f / %.2f / %.2f", sentForward, sentRight, sentRotate);

        telemetry.addData("Auto-aim (hold LT)", !aimHeld ? "off"
                : aimAssisting ? fmt("turning, tx %.1f", vision.goalTxFiltered)
                : vision.goalVisible ? "tag seen" : "searching for tags");
        telemetry.addData("Limelight", limelightStatus());
        telemetry.addData("Tag IDs seen", vision.idsSeen);
        telemetry.addData("Goal distance (in)", "%.1f", goalDistanceIn);

        telemetry.addData("Outtake", "%s  target %.0f rpm  actual %.0f rpm  pw %.2f",
                isAuto() ? "AUTO" : "MANUAL", shoot.getTargetRpm(), shoot.getMeasuredRpm(),
                shoot.getFlywheelPower());
        telemetry.addData("Flywheel enabled / intake sensor stop", "%s / %s",
                isAuto() ? "AUTO" : flywheelEnabled, ByebyeConfig.TRANSFER_SENSOR_AUTO_STOP);
        telemetry.addData("Flywheel at speed / encoder fault", "%s / %s",
                shoot.isAtSpeed(), shoot.hasEncoderFault());
        telemetry.addData("Transfer", shoot.getTransferMode());
        telemetry.addData("Distance sensor (last, mm)", "%.1f", sensorMm);
        telemetry.addData("Hood / Rampa / Manuta", "%.2f / %.2f / %.2f",
                shoot.getHood(), shoot.getRampPos(), shoot.getHandPos());
        telemetry.addData("Turela", turretStatus());

        telemetry.addData("Pinpoint pose (in, deg)", !odom.isActive() ? "missing"
                : fmt("%.1f, %.1f, %.0f (%s)", odom.getX(), odom.getY(),
                Math.toDegrees(odom.getHeading()), odom.getStatus()));
        telemetry.addData("Yaw / Pitch / Roll", orientation(angles));
        telemetry.update();
    }

    private String limelightStatus() {
        if (!vision.isConnected()) return "MISSING (name it '" + ByebyeConfig.LIMELIGHT + "')";
        if (!vision.goalVisible) return "connected, no " + vision.getAlliance() + " tags";
        String distance = vision.has3d
                ? fmt("%.1f in", vision.goalDistanceIn)
                : "no 3D (turn on Full 3D in the pipeline)";
        return fmt("CELL %d (%d tags), tx %.1f, dist %s",
                vision.goalCell, vision.goalTagCount, vision.goalTx, distance);
    }

    private String turretStatus() {
        return shoot.hasTurela() ? fmt("one turret servo at %.2f", shoot.getTurretPosition())
                : "missing servo '" + ByebyeConfig.TURELA_SERVO + "'";
    }

    private static String orientation(YawPitchRollAngles a) {
        return fmt("%.1f / %.1f / %.1f", a.getYaw(AngleUnit.DEGREES),
                a.getPitch(AngleUnit.DEGREES), a.getRoll(AngleUnit.DEGREES));
    }

    // ---------- Utilitare ----------

    private boolean isRed() {
        return vision.getAlliance() == GoalVision.Alliance.RED;
    }

    // Citire bulk manuală: golim cache-ul o dată pe ciclu ca să avem date proaspete
    private void clearCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    private static String fmt(String format, Object... args) {
        return String.format(Locale.US, format, args);
    }
}
