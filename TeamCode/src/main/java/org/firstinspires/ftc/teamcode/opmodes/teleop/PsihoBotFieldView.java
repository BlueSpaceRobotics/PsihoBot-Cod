package org.firstinspires.ftc.teamcode.opmodes.teleop;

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
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrivePetru;

import java.util.List;

@TeleOp(name = "PsihoBotFieldView")
public class PsihoBotFieldView extends OpMode {

    // ======================= TUNING =======================
    static final double MAX_TICKS_OUTTAKE = 2400;
    static final double OUTTAKE_STEP_FINE = 30;     // ticks/s per bumper press
    static final double OUTTAKE_STEP_COARSE = 150;  // ticks/s per D-pad left/right press
    // Feed is allowed only when real speed is within this fraction of target
    static final double READY_TOLERANCE = 0.04;

    static final double MAX_TICKS_FATA = 0;
    static final double MAX_TICKS_SPATE = 0;
    static final double STICK_DEADZONE = 0.08;
    static final double DISTANCE_STOP_SPATE_MM = 40;
    static final double DISTANCE_STOP_FATA_MM = 70;
    static final double FEED_TIME_S = 1.5;
    static final double FRONT_FULL_TIME_S = 0.2;
    static final boolean DEBUG_TELEMETRY = true;

    static final double UNGHI_POS = 0.6;
    static final double RAMPA_START = 0.25, RAMPA_ALT = 1;
    static final double MANUTA_START = 0.4, MANUTA_ALT = 0.2;

    static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIR =
            RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD;
    static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIR =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

    // ======================= TRANSFER MODES =======================
    enum TransferMode {
        OFF(0, 0),
        INTAKE(1, 0.5),
        INTAKE_SPATE_FULL(1, 0),
        REVERSE(-1, -0.5),
        FEED(1, 0.5);

        final double fata, spate;
        TransferMode(double fata, double spate) { this.fata = fata; this.spate = spate; }
    }

    // ======================= HARDWARE =======================
    final MecanumDrivePetru drive = new MecanumDrivePetru();
    private List<LynxModule> hubs;
    private IMU imu;
    private DistanceSensor senzorDistantaFata;
    private DistanceSensor senzorDistantaSpate;

    private CachedMotor outtakeMotor, fataTransfer, spateTransfer;
    private CachedServo unghiServo, servoRampa, servoManutaTransfer;
    private Servo gearboxl, gearboxr;

    // ======================= STATE =======================
    private double velocityOuttake = 0;
    private TransferMode transferMode = TransferMode.OFF;
    private boolean rampaAlt = false;
    private boolean manutaAlt = false;
    private boolean manutaBeforeFeed = false;
    private double distantaFata = Double.NaN;
    private double distantaSpate = Double.NaN;
    private boolean frontBallSeen = false;

    private boolean lastRB, lastLB, lastY, lastA, lastX, lastB, lastOptions;
    private boolean lastDpadDown, lastDpadLeft, lastDpadRight;

    private final ElapsedTime feedTimer = new ElapsedTime();
    private final ElapsedTime frontBallTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private double lastNewForward = 0, lastNewRight = 0;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        drive.init(hardwareMap);

        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtakeMotor = new CachedMotor(outtake, MAX_TICKS_OUTTAKE);

        DcMotorEx spate = hardwareMap.get(DcMotorEx.class, "spate_transfer");
        spate.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        spate.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        spate.setDirection(DcMotorSimple.Direction.REVERSE);
        spateTransfer = new CachedMotor(spate, MAX_TICKS_SPATE);

        DcMotorEx fata = hardwareMap.get(DcMotorEx.class, "fata_transfer");
        fata.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fata.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fata.setDirection(DcMotorSimple.Direction.FORWARD);
        fataTransfer = new CachedMotor(fata, MAX_TICKS_FATA);

        unghiServo = new CachedServo(hardwareMap.servo.get("Unghi_Servo"));
        servoRampa = new CachedServo(hardwareMap.servo.get("servoRampa"));
        servoManutaTransfer = new CachedServo(hardwareMap.servo.get("ServoManutaTransfer"));
        unghiServo.set(UNGHI_POS);
        servoRampa.set(RAMPA_START);
        servoManutaTransfer.set(MANUTA_START);
        gearboxl = hardwareMap.servo.get("gearboxl");
        gearboxr = hardwareMap.servo.get("gearboxr");
        gearboxl.setPosition(0.16);
        gearboxr.setPosition(0.16);

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO_DIR, USB_DIR)));

        senzorDistantaFata = hardwareMap.get(DistanceSensor.class, "senzorDistantaFata");
        senzorDistantaSpate = hardwareMap.get(DistanceSensor.class, "senzorDistantaSpate");
    }

    @Override
    public void start() {
        imu.resetYaw();
        loopTimer.reset();
        velocityOuttake = 1000;
        outtakeMotor.setTicks(velocityOuttake);
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        // ---------------- DRIVE ----------------
        double forward = deadzone(-gamepad1.left_stick_y);
        double right   = deadzone( gamepad1.left_stick_x);
        double rotate  = deadzone( gamepad1.right_stick_x);

        if (gamepad1.options && !lastOptions) imu.resetYaw();

        YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
        double heading = angles.getYaw(AngleUnit.RADIANS);

        if (gamepad1.right_trigger > 0.5) {
            drive.drive(forward, right, rotate);
            lastNewForward = forward;
            lastNewRight = right;
        } else {
            driveFieldRelative(forward, right, rotate, heading);
        }

        // ---------------- OUTTAKE SPEED (manual) ----------------
        if (gamepad1.right_bumper && !lastRB) velocityOuttake += OUTTAKE_STEP_FINE;
        if (gamepad1.left_bumper  && !lastLB) velocityOuttake -= OUTTAKE_STEP_FINE;
        if (gamepad1.dpad_right && !lastDpadRight) velocityOuttake += OUTTAKE_STEP_COARSE;
        if (gamepad1.dpad_left  && !lastDpadLeft)  velocityOuttake -= OUTTAKE_STEP_COARSE;
        if (gamepad1.dpad_down  && !lastDpadDown)  velocityOuttake = 0;   // stop flywheel
        velocityOuttake = Math.max(-MAX_TICKS_OUTTAKE, Math.min(MAX_TICKS_OUTTAKE, velocityOuttake));

        // ---------------- TRANSFER ----------------
        boolean intakeOn = transferMode == TransferMode.INTAKE
                || transferMode == TransferMode.INTAKE_SPATE_FULL;

        if (transferMode != TransferMode.FEED) {
            if (gamepad1.a && !lastA) {
                transferMode = intakeOn ? TransferMode.OFF : TransferMode.INTAKE;
            }
            if (gamepad1.y && !lastY) {
                transferMode = (transferMode == TransferMode.REVERSE) ? TransferMode.OFF : TransferMode.REVERSE;
            }
        }

        // B: feed only if the flywheel is at speed (hold LEFT TRIGGER + B to force)
        // B: feed the outtake, always
        if (gamepad1.b && !lastB && transferMode != TransferMode.FEED){
            manutaBeforeFeed = manutaAlt;
            manutaAlt = !manutaAlt;
            transferMode = TransferMode.FEED;
            feedTimer.reset();
        }
        if (transferMode == TransferMode.FEED && feedTimer.seconds() >= FEED_TIME_S) {
            manutaAlt = manutaBeforeFeed;
            transferMode = TransferMode.OFF;
        }

        distantaSpate = senzorDistantaSpate.getDistance(DistanceUnit.MM);
        distantaFata = senzorDistantaFata.getDistance(DistanceUnit.MM);
        if (transferMode == TransferMode.INTAKE) {
            if (!Double.isNaN(distantaSpate) && distantaSpate < DISTANCE_STOP_SPATE_MM) {
                transferMode = TransferMode.INTAKE_SPATE_FULL;
            }
        }
        if (transferMode == TransferMode.INTAKE || transferMode == TransferMode.INTAKE_SPATE_FULL) {
            if (!Double.isNaN(distantaFata) && distantaFata < DISTANCE_STOP_FATA_MM) {
                if (!frontBallSeen) {
                    frontBallSeen = true;
                    frontBallTimer.reset();
                } else if (frontBallTimer.seconds() >= FRONT_FULL_TIME_S) {
                    transferMode = TransferMode.OFF;
                    frontBallSeen = false;
                }
            } else {
                frontBallSeen = false;
            }
        } else {
            frontBallSeen = false;
        }

        // ---------------- SERVOS ----------------
        if (gamepad1.x && !lastX) rampaAlt = !rampaAlt;

        // ---------------- WRITE OUTPUTS ----------------
        outtakeMotor.setTicks(velocityOuttake);
        fataTransfer.setFraction(transferMode.fata);
        spateTransfer.setFraction(transferMode.spate);
        servoRampa.set(rampaAlt ? RAMPA_ALT : RAMPA_START);
        servoManutaTransfer.set(manutaAlt ? MANUTA_ALT : MANUTA_START);

        // ---------------- SAVE BUTTON STATES ----------------
        lastRB = gamepad1.right_bumper;
        lastLB = gamepad1.left_bumper;
        lastY = gamepad1.y;
        lastA = gamepad1.a;
        lastX = gamepad1.x;
        lastB = gamepad1.b;
        lastOptions = gamepad1.options;
        lastDpadDown = gamepad1.dpad_down;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;

        // ---------------- TELEMETRY ----------------
        telemetry.addData("Loop", "%.1f ms (%.0f Hz)", loopMs, loopMs > 0 ? 1000.0 / loopMs : 0);
        telemetry.addData("Outtake READY", outtakeReady());
        telemetry.addData("Velocity Outtake (setting)", "%.0f", velocityOuttake);
        telemetry.addData("Outtake target / real", "%.0f / %.0f", outtakeMotor.target(), outtakeMotor.real());
        if (transferMode == TransferMode.FEED) {
            telemetry.addData("Transfer", "FEED (%.1f s left)", FEED_TIME_S - feedTimer.seconds());
        } else {
            telemetry.addData("Transfer", transferMode);
        }
        telemetry.addData("Distanta Fata / Spate (mm)", "%.0f / %.0f", distantaFata, distantaSpate);

        if (DEBUG_TELEMETRY) {
            telemetry.addData("Fata target / real", "%.0f / %.0f", fataTransfer.target(), fataTransfer.real());
            telemetry.addData("Spate target / real", "%.0f / %.0f", spateTransfer.target(), spateTransfer.real());
            telemetry.addData("Front ball seen (s)", "%.1f", frontBallSeen ? frontBallTimer.seconds() : 0.0);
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

    @Override
    public void stop() {
        drive.drive(0, 0, 0);
    }

    // ======================= HELPERS =======================

    /** True when the flywheel is on and its real speed is within READY_TOLERANCE of target. */
    private boolean outtakeReady() {
        double target = outtakeMotor.target();
        if (Double.isNaN(target) || Math.abs(target) < 1) return false;
        return Math.abs(outtakeMotor.real() - target) <= READY_TOLERANCE * Math.abs(target);
    }

    private void driveFieldRelative(double forward, double right, double rotate, double robotAngle) {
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

    // ======================= WRITE-CACHING WRAPPERS =======================
    private static final class CachedMotor {
        private static final double EPS = 1;
        private final DcMotorEx motor;
        private final double maxTicks;
        private double last = Double.NaN;

        CachedMotor(DcMotorEx motor, double maxTicks) {
            this.motor = motor;
            this.maxTicks = maxTicks > 0 ? maxTicks
                    : motor.getMotorType().getAchieveableMaxTicksPerSecond();
        }

        void setFraction(double fraction) { setTicks(fraction * maxTicks); }

        void setTicks(double ticks) {
            boolean mustStop = ticks == 0 && last != 0;
            if (Double.isNaN(last) || mustStop || Math.abs(ticks - last) > EPS) {
                motor.setVelocity(ticks);
                last = ticks;
            }
        }

        double target() { return last; }
        double real() { return motor.getVelocity(); }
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