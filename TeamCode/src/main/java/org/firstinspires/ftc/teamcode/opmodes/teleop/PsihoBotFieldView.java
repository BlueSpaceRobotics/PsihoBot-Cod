package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrivePetru;

import java.util.List;

@TeleOp(name = "PsihoBotFieldView")
public class PsihoBotFieldView extends OpMode {

    // ======================= TUNING =======================
    // The outtake power you set with the bumpers means "power at this voltage".
    static final double REFERENCE_VOLTAGE = 12.0;
    static final double STICK_DEADZONE = 0.08;
    static final double OUTTAKE_STEP = 0.05;
    static final double DISTANCE_STOP_MM = 20;      // ball closer than this = detected
    static final double FEED_TIME_S = 3.5;          // how long B runs the transfer into the outtake
    // Front sensor must see a ball this long without a break to stop the transfer
    // (a ball just rolling past is shorter and is ignored)
    static final double FRONT_FULL_TIME_S = 2.0;
    // Battery voltage changes slowly; reading it every loop wastes ~2 ms per loop.
    static final double VOLTAGE_READ_INTERVAL_S = 0.5;
    // Set to false in competition: fewer telemetry lines = less work per loop.
    static final boolean DEBUG_TELEMETRY = true;

    // Servo positions (first value = position at init, B / X toggles to the second)
    static final double UNGHI_POS = 0.6;
    static final double RAMPA_START = 0.2, RAMPA_ALT = 0.4;
    static final double MANUTA_START = 0.4, MANUTA_ALT = 0.2;

    // Control Hub mounting. Hub stands on its edge, USB ports point UP.
    // LOGO = which way the big REV-logo face looks, seen from behind the robot:
    // FORWARD, BACKWARD, LEFT or RIGHT. If Pitch/Roll aren't ~0 at rest, try the next one.
    static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIR =
            RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD;
    static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIR =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

    // ======================= TRANSFER MODES =======================
    enum TransferMode {
        OFF(0, 0),
        INTAKE(-1, -1),          // Y  (normal transfer)
        INTAKE_SPATE_FULL(-1, 0),// Y, back sensor saw a ball: spate stopped, fata keeps going
        REVERSE(0.5, 1),         // A  (fata, spate)
        FEED(-1, -1);            // B  feeding the outtake for FEED_TIME_S (vitezaTransferOuttake)

        final double fata, spate;
        TransferMode(double fata, double spate) { this.fata = fata; this.spate = spate; }
    }

    // ======================= HARDWARE =======================
    final MecanumDrivePetru drive = new MecanumDrivePetru();
    private List<LynxModule> hubs;
    private IMU imu;
    private VoltageSensor batteryVoltage;
    private DistanceSensor senzorDistantaFata;
    private DistanceSensor senzorDistantaSpate;

    // Motors/servos wrapped with a write cache: a command is only sent to the hub
    // when the value actually changes. Every hub write costs ~1-2 ms of loop time.
    private CachedMotor outtakeMotor, fataTransfer, spateTransfer;
    private CachedServo unghiServo, servoRampa, servoManutaTransfer;

    // ======================= STATE =======================
    private double velocityOuttake = 0;
    private TransferMode transferMode = TransferMode.OFF;
    private boolean rampaAlt = false;
    private boolean manutaAlt = false;
    private boolean manutaBeforeFeed = false;   // servo position to go back to after B
    private double voltage = REFERENCE_VOLTAGE;
    private double distantaFata = Double.NaN;
    private double distantaSpate = Double.NaN;
    private boolean frontBallSeen = false;      // front sensor currently sees a ball

    // Previous button states for edge detection
    private boolean lastRB, lastLB, lastY, lastA, lastX, lastB, lastOptions;

    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();
    private final ElapsedTime frontBallTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    // For debugging: what field-centric actually sends to the drive
    private double lastNewForward = 0, lastNewRight = 0;

    @Override
    public void init() {
        // BULK READS: all encoder/velocity/digital/analog reads of a hub come from one
        // command per loop instead of one command per read.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        drive.init(hardwareMap);

        DcMotor outtake = hardwareMap.dcMotor.get("outtake");
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtakeMotor = new CachedMotor(outtake);

        DcMotor spate = hardwareMap.dcMotor.get("spate_transfer");
        spate.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        spate.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        spate.setDirection(DcMotorSimple.Direction.FORWARD);
        spateTransfer = new CachedMotor(spate);

        DcMotor fata = hardwareMap.dcMotor.get("fata_transfer");
        fata.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fata.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fata.setDirection(DcMotorSimple.Direction.REVERSE);
        fataTransfer = new CachedMotor(fata);

        unghiServo = new CachedServo(hardwareMap.servo.get("Unghi_Servo"));
        servoRampa = new CachedServo(hardwareMap.servo.get("servoRampa"));
        servoManutaTransfer = new CachedServo(hardwareMap.servo.get("ServoManutaTransfer"));
        unghiServo.set(UNGHI_POS);
        servoRampa.set(RAMPA_START);
        servoManutaTransfer.set(MANUTA_START);

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO_DIR, USB_DIR)));

        batteryVoltage = hardwareMap.voltageSensor.iterator().next();
        senzorDistantaFata = hardwareMap.get(DistanceSensor.class, "senzorDistantaFata");
        senzorDistantaSpate = hardwareMap.get(DistanceSensor.class, "senzorDistantaSpate");
    }

    @Override
    public void start() {
        // Robot must be pointing "forward" when you press Start
        imu.resetYaw();
        voltageTimer.reset();
        loopTimer.reset();
    }

    @Override
    public void loop() {
        // Fresh bulk data for this loop (must be done once per loop in MANUAL mode)
        for (LynxModule hub : hubs) hub.clearBulkCache();

        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        // ---------------- DRIVE ----------------
        double forward = deadzone(-gamepad1.left_stick_y);
        double right   = deadzone( gamepad1.left_stick_x);
        double rotate  = deadzone( gamepad1.right_stick_x);

        // Point the robot "forward", then press Options to zero the heading (once per press)
        if (gamepad1.options && !lastOptions) imu.resetYaw();

        // IMU is a slow I2C device: read it ONCE per loop and reuse the result
        YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
        double heading = angles.getYaw(AngleUnit.RADIANS);

        if (gamepad1.right_trigger > 0.5) {
            drive.drive(forward, right, rotate);                 // robot-centric, for testing
            lastNewForward = forward;
            lastNewRight = right;
        } else {
            driveFieldRelative(forward, right, rotate, heading); // field-centric
        }

        // ---------------- OUTTAKE SPEED ----------------
        if (gamepad1.right_bumper && !lastRB) velocityOuttake += OUTTAKE_STEP;
        if (gamepad1.left_bumper  && !lastLB) velocityOuttake -= OUTTAKE_STEP;
        velocityOuttake = clamp(Math.round(velocityOuttake * 20) / 20.0);  // avoid float drift

        // ---------------- TRANSFER ----------------
        boolean intakeOn = transferMode == TransferMode.INTAKE
                || transferMode == TransferMode.INTAKE_SPATE_FULL;

        // Y and A are ignored while B is feeding the outtake.
        // Each button toggles its own mode; pressing it from another mode switches directly.
        if (transferMode != TransferMode.FEED) {
            if (gamepad1.y && !lastY) {
                transferMode = intakeOn ? TransferMode.OFF : TransferMode.INTAKE;
            }
            if (gamepad1.a && !lastA) {
                transferMode = (transferMode == TransferMode.REVERSE) ? TransferMode.OFF : TransferMode.REVERSE;
            }
        }

        // B: move the hand servo, feed the outtake for FEED_TIME_S, then servo back + transfer off
        if (gamepad1.b && !lastB && transferMode != TransferMode.FEED) {
            manutaBeforeFeed = manutaAlt;
            manutaAlt = !manutaAlt;
            transferMode = TransferMode.FEED;
            feedTimer.reset();
        }
        if (transferMode == TransferMode.FEED && feedTimer.seconds() >= FEED_TIME_S) {
            manutaAlt = manutaBeforeFeed;
            transferMode = TransferMode.OFF;
        }

        // Distance sensors are slow I2C: each one is read only while its result matters,
        // and only during the normal transfer, so they never block reverse or B.
        if (transferMode == TransferMode.INTAKE) {
            // Ball at the back -> stop only spate_transfer
            distantaSpate = senzorDistantaSpate.getDistance(DistanceUnit.MM);
            if (!Double.isNaN(distantaSpate) && distantaSpate < DISTANCE_STOP_MM) {
                transferMode = TransferMode.INTAKE_SPATE_FULL;
            }
        }
        if (transferMode == TransferMode.INTAKE || transferMode == TransferMode.INTAKE_SPATE_FULL) {
            // Ball at the front for FRONT_FULL_TIME_S -> transfer is full, stop everything
            distantaFata = senzorDistantaFata.getDistance(DistanceUnit.MM);
            if (!Double.isNaN(distantaFata) && distantaFata < DISTANCE_STOP_MM) {
                if (!frontBallSeen) {
                    frontBallSeen = true;               // just appeared: start counting
                    frontBallTimer.reset();
                } else if (frontBallTimer.seconds() >= FRONT_FULL_TIME_S) {
                    transferMode = TransferMode.OFF;
                    frontBallSeen = false;
                }
            } else {
                frontBallSeen = false;                  // ball gone: it was just passing by
            }
        } else {
            frontBallSeen = false;                      // not intaking: start fresh next time
        }

        // ---------------- SERVOS ----------------
        if (gamepad1.x && !lastX) rampaAlt = !rampaAlt;

        // ---------------- VOLTAGE COMPENSATION ----------------
        if (voltageTimer.seconds() > VOLTAGE_READ_INTERVAL_S) {
            double v = batteryVoltage.getVoltage();
            if (v > 1) voltage = v;
            voltageTimer.reset();
        }
        double outtakePower = clamp(velocityOuttake * REFERENCE_VOLTAGE / voltage);

        // ---------------- WRITE OUTPUTS (only sent if changed) ----------------
        outtakeMotor.set(outtakePower);
        fataTransfer.set(transferMode.fata);
        spateTransfer.set(transferMode.spate);
        servoRampa.set(rampaAlt ? RAMPA_ALT : RAMPA_START);
        servoManutaTransfer.set(manutaAlt ? MANUTA_ALT : MANUTA_START);
        // unghiServo is fixed at UNGHI_POS (set in init)

        // ---------------- SAVE BUTTON STATES ----------------
        lastRB = gamepad1.right_bumper;
        lastLB = gamepad1.left_bumper;
        lastY = gamepad1.y;
        lastA = gamepad1.a;
        lastX = gamepad1.x;
        lastB = gamepad1.b;
        lastOptions = gamepad1.options;

        // ---------------- TELEMETRY ----------------
        telemetry.addData("Loop", "%.1f ms (%.0f Hz)", loopMs, loopMs > 0 ? 1000.0 / loopMs : 0);
        if (transferMode == TransferMode.FEED) {
            telemetry.addData("Transfer", "FEED (%.1f s left)", FEED_TIME_S - feedTimer.seconds());
        } else {
            telemetry.addData("Transfer", transferMode);
        }
        telemetry.addData("Velocity Outtake (setting)", velocityOuttake);
        telemetry.addData("Outtake power (compensated)", "%.3f", outtakePower);
        telemetry.addData("Battery voltage", "%.2f", voltage);
        telemetry.addData("Distanta Fata / Spate (mm)", "%.0f / %.0f", distantaFata, distantaSpate);
        telemetry.addData("Front ball seen (s)", "%.1f", frontBallSeen ? frontBallTimer.seconds() : 0.0);

        if (DEBUG_TELEMETRY) {
            telemetry.addData("Yaw", "%.1f", angles.getYaw(AngleUnit.DEGREES));
            telemetry.addData("Pitch / Roll", "%.1f / %.1f",
                    angles.getPitch(AngleUnit.DEGREES), angles.getRoll(AngleUnit.DEGREES));
            telemetry.addData("Stick fwd/right", "%.2f / %.2f", forward, right);
            telemetry.addData("Rotate", "%.2f", rotate);
            telemetry.addData("Sent fwd/right", "%.2f / %.2f", lastNewForward, lastNewRight);
            double[] p = drive.getPowers();
            telemetry.addData("FL/FR", "%.2f / %.2f", p[0], p[1]);
            telemetry.addData("BL/BR", "%.2f / %.2f", p[2], p[3]);
            telemetry.addData("Servo Rampa", rampaAlt ? RAMPA_ALT : RAMPA_START);
            telemetry.addData("Servo Manuta", manutaAlt ? MANUTA_ALT : MANUTA_START);
            telemetry.addData("Unghi Servo", UNGHI_POS);
        }
        telemetry.update();
    }

    private void driveFieldRelative(double forward, double right, double rotate, double robotAngle) {
        // Rotate the stick vector by -heading
        double cos = Math.cos(-robotAngle);
        double sin = Math.sin(-robotAngle);
        double newRight   = right * cos - forward * sin;
        double newForward = right * sin + forward * cos;
        lastNewForward = newForward;
        lastNewRight = newRight;
        drive.drive(newForward, newRight, rotate);
    }

    private static double deadzone(double v) {
        return Math.abs(v) < STICK_DEADZONE ? 0 : v;
    }

    private static double clamp(double v) {
        return Math.max(-1.0, Math.min(1.0, v));
    }

    // ======================= WRITE-CACHING WRAPPERS =======================
    private static final class CachedMotor {
        private static final double EPS = 0.005;
        private final DcMotor motor;
        private double last = Double.NaN;

        CachedMotor(DcMotor motor) { this.motor = motor; }

        void set(double power) {
            boolean mustStop = power == 0 && last != 0;   // always let an exact 0 through
            if (Double.isNaN(last) || mustStop || Math.abs(power - last) > EPS) {
                motor.setPower(power);
                last = power;
            }
        }
    }

    private static final class CachedServo {
        private final Servo servo;
        private double last = Double.NaN;

        CachedServo(Servo servo) { this.servo = servo; }

        void set(double position) {
            if (position != last) {
                servo.setPosition(position);
                last = position;
            }
        }
    }
}
