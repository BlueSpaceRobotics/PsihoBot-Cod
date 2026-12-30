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
import org.firstinspires.ftc.teamcode.control.ServoWrapper;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrivePetru;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.util.List;
import java.util.Locale;

@TeleOp(name = "PsihoBotFieldView")
public class PsihoBotFieldView extends OpMode {

    // ======================= TUNING =======================
    // OUTTAKE: speed in encoder ticks per second, from -MAX_TICKS_OUTTAKE to +MAX_TICKS_OUTTAKE
    static final double MAX_TICKS_OUTTAKE = 2400;
    // Ticks per second per bumper press. Fine on purpose: auto mode already puts the
    // speed in the right area, so the bumpers only ever trim it while calibrating.
    static final double OUTTAKE_STEP = 40;

    // OUTTAKE VELOCITY PIDF. The hub runs this loop internally, far faster than this
    // OpMode's loop - that is why the speed is commanded with setVelocity instead of a
    // controller written here.
    //
    // TUNING ORDER: F alone first, unloaded, until the speed holds its target. F is
    // 32767 divided by the motor's REAL free speed in ticks/s, so fix MAX_TICKS_OUTTAKE
    // to that free speed and F follows. Then raise P until the flywheel recovers
    // quickly after a ball without hunting. With ~600 g of flywheel the system is slow
    // and smooth, so P can stay low.
    //
    // I and D stay at 0 on purpose: integral windup on a flywheel makes it overshoot
    // after every single ball, which is the opposite of what you want.
    //
    // NOTE: these are in the hub's internal 0-32767 units, NOT 0-1 power. Gains copied
    // from a hand-written controller will be off by about four orders of magnitude.
    static final double OUTTAKE_F = 23.7;
    static final double OUTTAKE_P = 200;   // a tenth of F is the usual start
    static final double OUTTAKE_I = 0.0;
    static final double OUTTAKE_D = 0.0;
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

    // ================= AUTO SHOOTING (D-pad down turns it on) =================
    // The speed comes from projectile motion, not from a table of speeds. With the
    // hood fixed there is ONE launch angle, so the physics gives the whole curve once
    // these three measurements are in. Measure each one ONCE:
    static final double LAUNCH_ANGLE_DEG = Double.NaN;  // hood exit angle above horizontal (phone level on the ramp)
    static final double LAUNCH_HEIGHT_CM = Double.NaN;  // floor -> where the ball leaves the hood
    static final double G_CM_S2 = 981.0;                // gravity, cm/s^2

    // CELL opening height above the TILES. DERIVED, not quoted: the BIOBUZZ manual
    // (TU14, section 9.6.1) gives the HIVE pivot axis at 43.95 in. (111.65 cm) above the
    // TILES, and 9.6.2 gives the two CELLS approximately 18.8 in. (47.8 cm) apart. With
    // the pivot midway between them the raised CELL centre sits about 23.9 cm above the
    // pivot, so 111.65 + 23.9 = 135.6 cm. The exact plane of the opening is only shown
    // in Figure 9-10, which is an image, and the CELL is 12 in. (30.5 cm) deep - so
    // treat this as +/- 15 cm until you measure it with a tape.
    static final double GOAL_HEIGHT_CM = 135.6;

    // The one thing physics CANNOT tell you: how much ball speed you get per tick of
    // flywheel. Slip, compression, wheel radius and gearing all live in this number,
    // so it has to come from shots that actually scored.
    //
    // HOW TO CALIBRATE: park at a distance and read "Dist to goal". Turn auto ON to get
    // near the right speed, then turn it OFF - the speed stays where auto left it - and
    // trim with the bumpers until it scores. Write the pair into the arrays below.
    // Two or three spread-out points is enough - the code
    // fits K from them and shows you the spread, so you can tell a good fit from a bad
    // one. Leave the arrays empty to use TICKS_TO_BALL_SPEED as-is.
    static final double[] MEASURED_DIST_CM = { };
    static final double[] MEASURED_TICKS   = { };
    /** Ball speed in cm/s per tick/s of flywheel. Only used if the arrays are empty. */
    static final double TICKS_TO_BALL_SPEED = 0.55;
    // The auto target is rounded to this so the write cache keeps working: an
    // un-rounded target moves a fraction of a tick every loop, which would send a
    // hub command every loop (see CachedMotor.EPS).
    static final double TICKS_QUANTUM = 10;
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
    private CachedMotor outtakeMotor, fataTransfer, spateTransfer;
    private CachedServo unghiServo, servoRampa, servoManutaTransfer;
    private Odometry odo;
    private Turret turret;
    private ServoWrapper RGBIndicatorLight;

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
    private boolean lastDpadDown = false;
    private double empty = 1;
    static final double green = 0.500;
    static final double orange = 0.333;
    static final double red = 0.280;
    private double distToBasket = 0;
    /** Biggest target-minus-real speed seen in the current B burst, ticks per second. */
    private double worstDipTicks = 0;
    private double requiredSpeed = Double.NaN;  // cm/s the ball needs right now
    private boolean shotReachable = false;      // false = too close for this launch angle
    private boolean shotClipped = false;        // true = needs more speed than the motor has
    private double entryAngle = Double.NaN;     // degrees, negative = falling into the CELL
    private boolean ballDescending = false;     // false = flies over the upwards-facing CELL
    private boolean geometryFilled = false;
    private double fittedK = TICKS_TO_BALL_SPEED;
    private double fitSpreadPct = 0;            // how much the measured points disagree
    @Override
    public void init() {
        // BULK READS: all encoder/velocity/digital/analog reads of a hub come from one
        // command per loop instead of one command per read.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        drive.init(hardwareMap);

        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // After setMode, which resets the coefficients to the motor type's defaults
        outtake.setVelocityPIDFCoefficients(OUTTAKE_P, OUTTAKE_I, OUTTAKE_D, OUTTAKE_F);
        // FLOAT, never BRAKE. Dumping ~600 g of spinning flywheel into the motor
        // controller every time the command hits zero is hard on both, and a braking
        // flywheel undershoots whenever you lower the target.
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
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

        Servo RGBIndicator = hardwareMap.get(Servo.class, "RGBIndicator");
        RGBIndicatorLight = new ServoWrapper(RGBIndicator);
    }

    @Override
    public void start() {
        // Robot must be pointing "forward" when you press Start
        imu.resetYaw();
        // A sum with an EMPTY (NaN) in it is NaN, so this is true only when all are filled in
        positionsFilled = !Double.isNaN(LEFT_GOAL_FORWARD + LEFT_GOAL_RIGHT + RIGHT_GOAL_FORWARD
                + RIGHT_GOAL_RIGHT + START_FORWARD + START_RIGHT + HALF_LINE_RIGHT);
        geometryFilled = !Double.isNaN(LAUNCH_ANGLE_DEG + LAUNCH_HEIGHT_CM + GOAL_HEIGHT_CM);
        fitK();
        if (positionsFilled) {
            // Odometry uses x = forward, y = left, so "right" becomes -y
            odo.setPose(START_FORWARD, -START_RIGHT, START_HEADING);
            useLeftGoal = START_RIGHT <= HALF_LINE_RIGHT;
        }
        loopTimer.reset();
        distantaFata = senzorDistantaFata.getDistance(DistanceUnit.MM);
        if(distantaFata < DISTANCE_STOP_FATA_MM){
            RGBIndicatorLight.setPosition(green);
        }else {
            RGBIndicatorLight.setPosition(red);
        }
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
                empty = 0;
            }
        }

        // B: move the hand servo, feed the outtake for FEED_TIME_S, then servo back + transfer off
        if (gamepad1.b && !lastB && transferMode != TransferMode.FEED) {
            manutaBeforeFeed = manutaAlt;
            manutaAlt = !manutaAlt;
            transferMode = TransferMode.FEED;
            feedTimer.reset();
            worstDipTicks = 0;          // measure the dip fresh for this burst
        }
        if (transferMode == TransferMode.FEED && feedTimer.seconds() >= FEED_TIME_S) {
            manutaAlt = manutaBeforeFeed;
            transferMode = TransferMode.OFF;
            empty = 0;
        }

        // Both sensors are read every loop, in every mode, so telemetry is always live.
        // They only STOP motors while pulling balls in (A), never during reverse (Y) or B.
        distantaSpate = senzorDistantaSpate.getDistance(DistanceUnit.MM);
        distantaFata = senzorDistantaFata.getDistance(DistanceUnit.MM);
        if (transferMode == TransferMode.INTAKE) {
            // Ball at the back -> stop only spate_transfer
            if (!Double.isNaN(distantaSpate) && distantaSpate < DISTANCE_STOP_SPATE_MM) {
                transferMode = TransferMode.INTAKE_SPATE_FULL;
                RGBIndicatorLight.setPosition(orange);
                empty = 0.25;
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
                    empty = 1;
                    RGBIndicatorLight.setPosition(green);
                }
            } else {
                frontBallSeen = false;                  // ball gone: it was just passing by
            }
        } else {
            frontBallSeen = false;                      // not intaking: start fresh next time
        }
        if(empty == 0)
            RGBIndicatorLight.setPosition(red);

        // ---------------- SERVOS ----------------
        if (gamepad1.x && !lastX) rampaAlt = !rampaAlt;

        // ---------------- TURRET + AUTO SHOOTING ----------------
        odo.update();
        if (gamepad1.dpad_up && !lastDpadUp && positionsFilled) turretTracking = !turretTracking;
        if (gamepad1.dpad_down && !lastDpadDown && positionsFilled) autoOuttake = !autoOuttake;

        // Left half of the field -> left goal, right half -> right goal.
        // Close to the line, keep the current one so the turret doesn't flick back and forth.
        double robotRight = -odo.y;
        if (robotRight < HALF_LINE_RIGHT - GOAL_SWITCH_MARGIN) useLeftGoal = true;
        else if (robotRight > HALF_LINE_RIGHT + GOAL_SWITCH_MARGIN) useLeftGoal = false;

        double goalForward = useLeftGoal ? LEFT_GOAL_FORWARD : RIGHT_GOAL_FORWARD;
        double goalRight   = useLeftGoal ? LEFT_GOAL_RIGHT   : RIGHT_GOAL_RIGHT;
        // Odometry is x = forward, y = left, so "right" becomes -y (same as turret.aimAt).
        // Both turret offsets in Turret.java are 0, so the turret sits on the tracking
        // point; if you ever set them, measure the distance from there instead.
        distToBasket = Math.hypot(goalForward - odo.x, -goalRight - odo.y);

        // Runs every loop, so it follows both driving and rotating
        if (turretTracking) {
            goalReachable = turret.aimAt(goalForward, -goalRight, odo);
        }

        // AUTO SPEED: projectile motion decides the speed. The bumpers still work while
        // this is off, which is how you calibrate K in the first place.
        requiredSpeed = requiredBallSpeed(distToBasket);
        shotReachable = !Double.isNaN(requiredSpeed);
        entryAngle = shotReachable ? entryAngleDeg(distToBasket, requiredSpeed) : Double.NaN;
        ballDescending = shotReachable && entryAngle < 0;
        if (autoOuttake && positionsFilled && geometryFilled) {
            if (shotReachable) {
                double want = requiredSpeed / fittedK;
                // Never ask for more than the motor has. If this clips, the shot is out
                // of range: the telemetry says so instead of quietly undershooting.
                shotClipped = want > MAX_TICKS_OUTTAKE;
                want = Math.min(want, MAX_TICKS_OUTTAKE);
                velocityOuttake = Math.round(want / TICKS_QUANTUM) * TICKS_QUANTUM;
            }
            // Not reachable: leave the speed where it is rather than command nonsense.
        }

        // How far the speed fell behind the target during this burst. This is the
        // number that says whether the flywheel recovers fast enough between balls.
        if (outtakeMotor.target() > 100) {
            worstDipTicks = Math.max(worstDipTicks, outtakeMotor.target() - outtakeMotor.real());
        }

        // ---------------- WRITE OUTPUTS (only sent if changed) ----------------
        outtakeMotor.setTicks(velocityOuttake);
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
        lastDpadDown = gamepad1.dpad_down;

        // ---------------- TELEMETRY ----------------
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

        telemetry.addData("Auto outtake (D-pad down)", !positionsFilled ? "FILL IN THE POSITIONS"
                : !geometryFilled ? "MEASURE ANGLE / HEIGHTS"
                : !autoOuttake ? "OFF - bumpers set the speed"
                : !shotReachable ? "ON - TOO CLOSE for this angle"
                : !ballDescending ? "ON - STILL CLIMBING, flies over the CELL"
                : shotClipped ? "ON - TOO FAR (speed clipped)" : "ON");
        telemetry.addData("Dist to goal (cm)", "%.1f", distToBasket);
        if (geometryFilled) {
            telemetry.addData("Ball speed needed (cm/s)", "%.0f", requiredSpeed);
            telemetry.addData("Entry angle (deg)", "%.1f  (negative = falling in)", entryAngle);
            telemetry.addData("K (cm/s per tick)", Double.isNaN(fitSpreadPct)
                    ? String.format(Locale.US, "%.4f (not fitted - using default)", fittedK)
                    : String.format(Locale.US, "%.4f (spread %.1f%%)", fittedK, fitSpreadPct));
        }
        telemetry.addData("Worst dip this burst (ticks/s)", "%.0f", worstDipTicks);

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

    /**
     * Ball speed, in cm/s, needed to drop through the goal from distCm away.
     *
     * Projectile motion with a FIXED launch angle th, from launch height h to goal
     * height H:
     *     H = h + d*tan(th) - g*d^2 / (2 * v^2 * cos^2(th))
     * solved for v.
     *
     * Returns NaN when the shot is geometrically impossible: at short range a flat-ish
     * angle means the ball is still below the goal when it arrives, and no amount of
     * speed fixes that. Shooting harder makes it worse, not better.
     *
     * For a fixed angle there is exactly one speed that puts the ball at (d, H), so the
     * trajectory is decided, not chosen. Whether it ARRIVES FALLING is then a separate
     * question - see entryAngleDeg. The BIOBUZZ CELL opening faces upwards, so a ball
     * still climbing at that point flies over it no matter how precise the speed is.
     */
    private static double requiredBallSpeed(double distCm) {
        if (!(distCm > 0) || Double.isNaN(LAUNCH_ANGLE_DEG + LAUNCH_HEIGHT_CM + GOAL_HEIGHT_CM)) {
            return Double.NaN;
        }
        double th = Math.toRadians(LAUNCH_ANGLE_DEG);
        double rise = GOAL_HEIGHT_CM - LAUNCH_HEIGHT_CM;
        double denom = 2.0 * (distCm * Math.tan(th) - rise);
        if (denom <= 0) return Double.NaN;          // cannot reach the goal height at all
        return (distCm / Math.cos(th)) * Math.sqrt(G_CM_S2 / denom);
    }

    /**
     * The angle the ball is travelling at when it arrives, in degrees. Negative means
     * falling, which is what an upwards-facing CELL needs; steeper is better, because
     * the opening presents more area to a steep ball and the CELL is 30.5 cm deep.
     * Positive means the ball is still climbing and will sail over the opening.
     */
    private static double entryAngleDeg(double distCm, double ballSpeed) {
        if (Double.isNaN(ballSpeed) || ballSpeed <= 0) return Double.NaN;
        double th = Math.toRadians(LAUNCH_ANGLE_DEG);
        double cos = Math.cos(th);
        double slope = Math.tan(th) - G_CM_S2 * distCm / (ballSpeed * ballSpeed * cos * cos);
        return Math.toDegrees(Math.atan(slope));
    }

    /**
     * Works out ball-speed-per-tick from the shots you measured. Each measured pair
     * implies its own K; a good set agrees closely. fitSpreadPct is how much they
     * disagree - above a few percent means the geometry numbers are off, or the shots
     * were not actually repeatable, and the fit should not be trusted.
     */
    private void fitK() {
        double sum = 0, lo = Double.MAX_VALUE, hi = 0;
        int n = 0;
        int pairs = Math.min(MEASURED_DIST_CM.length, MEASURED_TICKS.length);
        for (int i = 0; i < pairs; i++) {
            double v = requiredBallSpeed(MEASURED_DIST_CM[i]);
            if (Double.isNaN(v) || MEASURED_TICKS[i] <= 0) continue;
            double k = v / MEASURED_TICKS[i];
            sum += k; n++;
            lo = Math.min(lo, k);
            hi = Math.max(hi, k);
        }
        if (n == 0) {
            fittedK = TICKS_TO_BALL_SPEED;          // nothing measured yet
            fitSpreadPct = Double.NaN;
            return;
        }
        fittedK = sum / n;
        fitSpreadPct = n > 1 ? 100.0 * (hi - lo) / fittedK : 0;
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