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
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrivePetru;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.util.List;

@TeleOp(name = "PsihoBotFieldView")
public class PsihoBotFieldView extends OpMode {

    // ======================= TUNING =======================
    // OUTTAKE: speed in encoder ticks per second, from -MAX_TICKS_OUTTAKE to +MAX_TICKS_OUTTAKE
    static final double MAX_TICKS_OUTTAKE = 2400;
    static final double OUTTAKE_STEP = 120;         // ticks per second added by each bumper press
    // TRANSFER: the speeds in this file are fractions of the motor's top speed (1 = top, 0.5 = half).
    // Top speed in ticks per second; 0 = use the motor type chosen in the robot configuration.
    static final double MAX_TICKS_FATA = 0;
    static final double MAX_TICKS_SPATE = 0;
    static final double STICK_DEADZONE = 0.08;
    // Ball closer than this (mm) = detected
    static final double DISTANCE_STOP_SPATE_MM = 40;
    static final double DISTANCE_STOP_FATA_MM = 50;
    static final double FEED_TIME_S = 1.5;          // how long B runs the transfer into the outtake
    // Front sensor must see a ball this long without a break to stop the transfer
    // (a ball just rolling past is shorter and is ignored)
    static final double FRONT_FULL_TIME_S = 0.2;
    // Set to false in competition: fewer telemetry lines = less work per loop.
    static final boolean DEBUG_TELEMETRY = true;

    // Servo positions (first value = position at init, B / X toggles to the second)
    static final double UNGHI_POS = 0.6;
    static final double RAMPA_START = 0.25, RAMPA_ALT = 0.95;
    static final double MANUTA_START = 0.4, MANUTA_ALT = 0.2;

    // ================= TURRET: FILL IN THESE POSITIONS (cm) =================
    // Stand behind the robot at the start, looking the way it faces.
    //   FORWARD = cm from the wall BEHIND the robot
    //   RIGHT   = cm from the wall on the LEFT
    // Replace every EMPTY with a number. Tracking stays off until all are filled in.
    static final double EMPTY = Double.NaN;

    // Left blue goal: the point on the floor right under it
    static final double LEFT_GOAL_FORWARD = 150;
    static final double LEFT_GOAL_RIGHT = 120;
    // Right blue goal: the point on the floor right under it
    static final double RIGHT_GOAL_FORWARD = 150;
    static final double RIGHT_GOAL_RIGHT = 240;
    // Center of the robot when you press Start
    static final double START_FORWARD = 21.8;  // half of 43.6 cm (front to back), back touching the wall
    static final double START_RIGHT = 16.7;    // half of 33.4 cm (side to side), left side touching the wall
    // Half of the field: left of this line = left goal, right of it = right goal
    static final double HALF_LINE_RIGHT = 180;
    // ========================================================================

    static final double START_HEADING = 0;          // 0 = robot faces straight forward at the start
    static final double GOAL_SWITCH_MARGIN = 8;     // cm past the line before the goal changes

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
        INTAKE(1, 0.5),           // A  pulls balls in
        INTAKE_SPATE_FULL(1, 0),  // A, back sensor saw a ball: spate stopped, fata keeps going
        REVERSE(-1, -0.5),        // Y  reverse
        FEED(1, 0.5);            // B  feeding the outtake for FEED_TIME_S (vitezaTransferOuttake)

        final double fata, spate;
        TransferMode(double fata, double spate) { this.fata = fata; this.spate = spate; }
    }

    // ======================= HARDWARE =======================
    final MecanumDrivePetru drive = new MecanumDrivePetru();
    private List<LynxModule> hubs;
    private IMU imu;
    private DistanceSensor senzorDistantaFata;
    private DistanceSensor senzorDistantaSpate;

    // Motors/servos wrapped with a write cache: a command is only sent to the hub
    // when the value actually changes. Every hub write costs ~1-2 ms of loop time.
    private CachedMotor  outtakeMotor, fataTransfer, spateTransfer;
    private DcMotorEx outtake;

    private CachedServo unghiServo, servoRampa, servoManutaTransfer;
    private Odometry odo;
    private Turret turret;

    // ======================= STATE =======================
    private double velocityOuttake = 0;         // ticks per second
    private TransferMode transferMode = TransferMode.OFF;
    private boolean rampaAlt = false;
    private boolean manutaAlt = false;
    private boolean manutaBeforeFeed = false;   // servo position to go back to after B
    private double distantaFata = Double.NaN;
    private double distantaSpate = Double.NaN;
    private boolean frontBallSeen = false;      // front sensor currently sees a ball

    // Previous button states for edge detection
    private boolean lastRB, lastLB, lastY, lastA, lastX, lastB, lastOptions;

    private final ElapsedTime feedTimer = new ElapsedTime();
    private final ElapsedTime frontBallTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    // For debugging: what field-centric actually sends to the drive
    private double lastNewForward = 0, lastNewRight = 0;

    // Turret tracking (D-pad up turns it on / off)
    private boolean turretTracking = false;
    private boolean useLeftGoal = true;         // the left goal is first
    private boolean positionsFilled = false;
    private boolean goalReachable = false;
    private boolean autoOuttake = false;
    private boolean lastDpadUp = false;
    private double distToBasket = 0;

    // ---------- Outtake Tuning ---------------
    private double highVelocity = 1030;
    private double lowVelocity = 500;
    double curTargetVelocity = highVelocity;
    double F = 0;
    double P = 0;
    double[] stepSizes = {1.0, 0.1, 0.01,0.001, 0.0001};
    int stepIndex = 0;
    @Override
    public void init() {
        // BULK READS: all encoder/velocity/digital/analog reads of a hub come from one
        // command per loop instead of one command per read.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        drive.init(hardwareMap);

        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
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
        turret = new Turret(hardwareMap);
        turret.goToStart();

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO_DIR, USB_DIR)));

        senzorDistantaFata = hardwareMap.get(DistanceSensor.class, "senzorDistantaFata");
        senzorDistantaSpate = hardwareMap.get(DistanceSensor.class, "senzorDistantaSpate");

        // Calibrates the Pinpoint: the robot must be still during init
        odo = new Odometry(hardwareMap);
        odo.reset();
    }

    @Override
    public void start() {
        // Robot must be pointing "forward" when you press Start
        imu.resetYaw();
        // A sum with an EMPTY (NaN) in it is NaN, so this is true only when all are filled in
        positionsFilled = !Double.isNaN(LEFT_GOAL_FORWARD + LEFT_GOAL_RIGHT + RIGHT_GOAL_FORWARD
                + RIGHT_GOAL_RIGHT + START_FORWARD + START_RIGHT + HALF_LINE_RIGHT);
        if (positionsFilled) {
            // Odometry uses x = forward, y = left, so "right" becomes -y
            odo.setPose(START_FORWARD, -START_RIGHT, START_HEADING);
            useLeftGoal = START_RIGHT <= HALF_LINE_RIGHT;
        }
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

        // ---------- Gamepad2 outtake test ----------------
        if(gamepad2.yWasPressed()){
            if(curTargetVelocity == highVelocity){
                curTargetVelocity = lowVelocity;
            }
            else {
                curTargetVelocity = highVelocity;
            }
        }
        if(gamepad2.bWasPressed()){
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        if(gamepad2.dpadLeftWasPressed()){
            F -= stepSizes[stepIndex];
        }
        if(gamepad2.dpadRightWasPressed()){
            F += stepSizes[stepIndex];
        }
        if(gamepad2.dpadUpWasPressed()){
            P += stepSizes[stepIndex];
        }
        if(gamepad2.dpadDownWasPressed()){
            P -= stepSizes[stepIndex];
        }

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        double curVelocity = outtake.getVelocity();
        double error = curTargetVelocity - curVelocity;

        // ---------------- OUTTAKE SPEED ----------------
        if (gamepad1.right_bumper && !lastRB) velocityOuttake += OUTTAKE_STEP;
        if (gamepad1.left_bumper  && !lastLB) velocityOuttake -= OUTTAKE_STEP;
        velocityOuttake = Math.max(-MAX_TICKS_OUTTAKE, Math.min(MAX_TICKS_OUTTAKE, velocityOuttake));

        // ---------------- TRANSFER ----------------
        boolean intakeOn = transferMode == TransferMode.INTAKE
                || transferMode == TransferMode.INTAKE_SPATE_FULL;

        // Y and A are ignored while B is feeding the outtake.
        // Each button toggles its own mode; pressing it from another mode switches directly.
        if (transferMode != TransferMode.FEED) {
            if (gamepad1.a && !lastA) {
                transferMode = intakeOn ? TransferMode.OFF : TransferMode.INTAKE;
            }
            if (gamepad1.y && !lastY) {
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

        // Both sensors are read every loop, in every mode, so telemetry is always live.
        // They only STOP motors while pulling balls in (A), never during reverse (Y) or B.
        distantaSpate = senzorDistantaSpate.getDistance(DistanceUnit.MM);
        distantaFata = senzorDistantaFata.getDistance(DistanceUnit.MM);
        if (transferMode == TransferMode.INTAKE) {
            // Ball at the back -> stop only spate_transfer
            if (!Double.isNaN(distantaSpate) && distantaSpate < DISTANCE_STOP_SPATE_MM) {
                transferMode = TransferMode.INTAKE_SPATE_FULL;
            }
        }
        if (transferMode == TransferMode.INTAKE || transferMode == TransferMode.INTAKE_SPATE_FULL) {
            // Ball at the front for FRONT_FULL_TIME_S -> transfer is full, stop everything
            if (!Double.isNaN(distantaFata) && distantaFata < DISTANCE_STOP_FATA_MM) {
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

        // ---------------- TURRET ----------------
        odo.update();
        if (gamepad1.dpad_up && !lastDpadUp && positionsFilled) turretTracking = !turretTracking;

        // Left half of the field -> left goal, right half -> right goal.
        // Close to the line, keep the current one so the turret doesn't flick back and forth.
        double robotRight = -odo.y;
        if (robotRight < HALF_LINE_RIGHT - GOAL_SWITCH_MARGIN) useLeftGoal = true;
        else if (robotRight > HALF_LINE_RIGHT + GOAL_SWITCH_MARGIN) useLeftGoal = false;

        // Runs every loop, so it follows both driving and rotating
        if (turretTracking) {
            goalReachable = turret.aimAt(
                    useLeftGoal ? LEFT_GOAL_FORWARD : RIGHT_GOAL_FORWARD,
                    -(useLeftGoal ? LEFT_GOAL_RIGHT : RIGHT_GOAL_RIGHT), odo);
        }

        // ---------------- WRITE OUTPUTS (only sent if changed) ----------------
        outtakeMotor.setTicks(curTargetVelocity);
        fataTransfer.setFraction(transferMode.fata);
        spateTransfer.setFraction(transferMode.spate);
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
        lastDpadUp = gamepad1.dpad_up;

        // ---------------- TELEMETRY ----------------
        telemetry.addData("Target Velocity", curTargetVelocity);

        telemetry.addData("Loop", "%.1f ms (%.0f Hz)", loopMs, loopMs > 0 ? 1000.0 / loopMs : 0);
        if (transferMode == TransferMode.FEED) {
            telemetry.addData("Transfer", "FEED (%.1f s left)", FEED_TIME_S - feedTimer.seconds());
        } else {
            telemetry.addData("Transfer", transferMode);
        }
        telemetry.addData("Velocity Outtake (setting)", velocityOuttake);
        // target / real speed in ticks per second: the two numbers should be close
        telemetry.addData("Outtake target / real", "%.0f / %.0f", outtakeMotor.target(), outtakeMotor.real());
        telemetry.addData("Fata target / real", "%.0f / %.0f", fataTransfer.target(), fataTransfer.real());
        telemetry.addData("Spate target / real", "%.0f / %.0f", spateTransfer.target(), spateTransfer.real());
        telemetry.addData("Distanta Fata / Spate (mm)", "%.0f / %.0f", distantaFata, distantaSpate);
        telemetry.addData("Front ball seen (s)", "%.1f", frontBallSeen ? frontBallTimer.seconds() : 0.0);

        telemetry.addData("Turret (D-pad up)", !positionsFilled ? "FILL IN THE POSITIONS"
                : !turretTracking ? "OFF"
                : (useLeftGoal ? "LEFT goal" : "RIGHT goal") + (goalReachable ? "" : " - OUT OF RANGE"));

        if (DEBUG_TELEMETRY) {
            telemetry.addData("Pinpoint", "%s  forward pod %d  sideways pod %d",
                    odo.getStatus(), odo.getForwardPodTicks(), odo.getSidewaysPodTicks());
            telemetry.addData("Odometry", "forward %.1f  right %.1f cm  heading %.1f",
                    odo.x, -odo.y, Math.toDegrees(odo.heading));
            telemetry.addData("Turret target (deg)", "%.1f", turret.getTargetAngle());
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

    // ======================= WRITE-CACHING WRAPPERS =======================
    private static final class CachedMotor {
        private static final double EPS = 1;              // ticks per second
        private final DcMotorEx motor;
        private final double maxTicks;                    // top speed, ticks per second
        private double last = Double.NaN;

        CachedMotor(DcMotorEx motor, double maxTicks) {
            this.motor = motor;
            this.maxTicks = maxTicks > 0 ? maxTicks
                    : motor.getMotorType().getAchieveableMaxTicksPerSecond();
        }

        /** fraction of top speed, -1 to 1 */
        void setFraction(double fraction) { setTicks(fraction * maxTicks); }

        /** ticks per second */
        void setTicks(double ticks) {
            boolean mustStop = ticks == 0 && last != 0;   // always let an exact 0 through
            if (Double.isNaN(last) || mustStop || Math.abs(ticks - last) > EPS) {
                motor.setVelocity(ticks);
                last = ticks;
            }
        }

        double target() { return last; }
        double real() { return motor.getVelocity(); }     // comes from the bulk read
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
