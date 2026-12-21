package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Single source of truth for Byebye hardware names, control gains and tuning values.
 * <p>
 * Values changed in Panels / FTC Dashboard (fields marked @Configurable at class level)
 * are picked up when an OpMode starts. Do not hardcode these numbers in OpModes.
 */
@Configurable
public class ByebyeConfig {
    // =====================================================================
    // HARDWARE NAMES - active Byebye robot
    // =====================================================================
    public static String FRONT_LEFT_MOTOR = "front_left_motor";
    public static String FRONT_RIGHT_MOTOR = "front_right_motor";
    public static String BACK_LEFT_MOTOR = "back_left_motor";
    public static String BACK_RIGHT_MOTOR = "back_right_motor";

    public static boolean FRONT_LEFT_REVERSED = true;
    public static boolean FRONT_RIGHT_REVERSED = false;
    public static boolean BACK_LEFT_REVERSED = true;
    public static boolean BACK_RIGHT_REVERSED = false;

    public static String IMU = "imu";
    public static String OUTTAKE_MOTOR = "outtake";
    public static String TRANSFER_FRONT_MOTOR = "fata_transfer";
    public static String TRANSFER_BACK_MOTOR = "spate_transfer";
    public static String ANGLE_SERVO = "Unghi_Servo";
    public static String RAMP_SERVO = "servoRampa";
    public static String HAND_SERVO = "ServoManutaTransfer";
    public static String TURELA_SERVO = "turela";
    public static String DISTANCE_SENSOR = "senzorDistanta";
    public static String LIMELIGHT = "limelight";
    public static String PINPOINT = "pinpoint";

    // =====================================================================
    // HARDWARE NAMES - legacy classes kept for reference (Intake/Launcher)
    // =====================================================================
    public static String INTAKE_MOTOR = "intake";
    public static String INTAKE_COLOR_SENSOR = "sensor_color";
    public static String LAUNCHER_LEFT_MOTOR = "launcher_left";
    public static String LAUNCHER_RIGHT_MOTOR = "launcher_right";
    public static String GATE_SERVO = "gate";
    public static String HOOD_SERVO = "hood";

    // =====================================================================
    // VOLTAGE / TIMING
    // =====================================================================
    public static double NOMINAL_VOLTAGE = 12.0;
    public static long VOLTAGE_READ_INTERVAL_MS = 250;
    public static double MIN_VOLTAGE_FOR_COMP = 6.0;

    // =====================================================================
    // DRIVE / INPUT (Byebye TeleOp)
    // =====================================================================
    public static double TELEOP_STICK_DEADZONE = 0.08;
    public static double TRIGGER_THRESHOLD = 0.5;
    public static double DRIVE_POWER_EXPO = 1.5;
    public static double TURN_POWER_EXPO = 1.5;
    public static double SLOW_MODE_SCALE = 0.4;
    public static boolean ROTATE_POSITIVE_IS_CLOCKWISE = true;

    public static boolean DRIVE_VOLTAGE_COMP = true;
    public static double DRIVE_MAX_VOLTAGE_BOOST = 1.25;

    // Heading hold
    public static boolean HEADING_HOLD_DEFAULT = false;
    public static double HEADING_HOLD_KP = 1.2;
    public static double HEADING_HOLD_MAX_TURN = 0.4;
    public static double HEADING_HOLD_DEADBAND_DEG = 1.0;
    public static long HEADING_HOLD_DELAY_MS = 250;

    // Vision auto-aim while LT is held
    public static double ROBOT_AIM_KP = 0.02;
    public static double ROBOT_AIM_MAX_TURN = 0.5;
    public static double ROBOT_AIM_DEADBAND_DEG = 0.7;
    public static double READY_AIM_TOLERANCE_DEG = 1.5;

    // =====================================================================
    // START POSES (field coordinates, inches / degrees)
    // Blue is the reference side; red is the mirrored start pose.
    // =====================================================================
    public static double BLUE_START_X = 72.0;
    public static double BLUE_START_Y = 9.0;
    public static double BLUE_START_HEADING_DEG = 90.0;

    public static double RED_START_X = 72.0;
    public static double RED_START_Y = 135.0;
    public static double RED_START_HEADING_DEG = -90.0;

    public static double startX(boolean red) {
        return red ? RED_START_X : BLUE_START_X;
    }

    public static double startY(boolean red) {
        return red ? RED_START_Y : BLUE_START_Y;
    }

    public static double startHeadingDeg(boolean red) {
        return red ? RED_START_HEADING_DEG : BLUE_START_HEADING_DEG;
    }

    // =====================================================================
    // FLYWHEEL / OUTTAKE (closed-loop velocity control)
    // =====================================================================
    public static double FLYWHEEL_KV = 1.0 / 6000.0;
    public static double FLYWHEEL_KS = 0.0;
    public static double FLYWHEEL_KP = 0.0004;
    public static double FLYWHEEL_KI = 0.0;
    public static double FLYWHEEL_KD = 0.0;
    public static double FLYWHEEL_TICKS_PER_REV = 28.0;
    public static double FLYWHEEL_TOLERANCE_RPM = 75.0;
    public static double FLYWHEEL_TOLERANCE_FRACTION = 0.02;
    public static long FLYWHEEL_AT_SPEED_HOLD_MS = 150;
    public static double OUTTAKE_RPM_STEP = 100.0;
    public static double OUTTAKE_DEFAULT_RPM = 3500.0;

    public static double DISTANCE_FILTER_ALPHA = 0.3;

    // Shot table: distance (in) -> flywheel RPM / hood servo position (0..1)
    public static boolean USE_SHOT_TABLE = true;
    public static double[] SHOT_DISTANCES_IN = {24.0, 48.0, 72.0, 96.0};
    public static double[] SHOT_RPMS = {3000.0, 3400.0, 3800.0, 4200.0};
    public static double[] SHOT_HOODS = {0.3, 0.4, 0.5, 0.6};

    // =====================================================================
    // TRANSFER + SERVOS
    // =====================================================================
    public static double INTAKE_FRONT_POWER = -1.0;
    public static double INTAKE_BACK_POWER = -1.0;
    public static double REVERSE_FRONT_POWER = 0.5;
    public static double REVERSE_BACK_POWER = 1.0;
    public static double SENSOR_STOP_MM = 20.0;
    public static int SENSOR_CONFIRM_READS = 2;
    // Leave intake running until the driver toggles it off; enable only if the sensor
    // is reliably positioned to detect a ball at the transfer stop point.
    public static boolean TRANSFER_SENSOR_AUTO_STOP = false;

    public static double RAMP_POS_A = 0.2;
    public static double RAMP_POS_B = 0.4;
    public static double MANUTA_POS_A = 0.4;
    public static double MANUTA_POS_B = 0.2;

    public static double ANGLE_START = 0.6;
    public static double ANGLE_STEP = 0.02;
    public static double ANGLE_MIN = 0.0;
    public static double ANGLE_MAX = 1.0;

    // One turret servo (azimuth). ANGLE_SERVO above is the launcher hood/pitch.
    public static double TURELA_POS = 0.5;
    public static double TURELA_STEP = 0.02;
    public static double TURELA_MIN = 0.0;
    public static double TURELA_MAX = 1.0;

    // =====================================================================
    // VISION (Limelight tag detection)
    // =====================================================================
    public static int LIMELIGHT_PIPELINE = 0;
    public static int LIMELIGHT_POLL_HZ = 100;
    public static int VISION_RED_FIRST_ID = 30;
    public static int VISION_RED_LAST_ID = 37;
    public static int VISION_BLUE_FIRST_ID = 38;
    public static int VISION_BLUE_LAST_ID = 45;
    public static int VISION_TAGS_PER_CELL = 4;

    public static double VISION_CAMERA_PITCH_DEG = 30.0;
    public static double VISION_DISTANCE_OFFSET_IN = 0.0;
    public static long VISION_MAX_STALENESS_MS = 120;
    public static double VISION_TX_FILTER_ALPHA = 0.7;

    // =====================================================================
    // PINPOINT ODOMETRY
    // =====================================================================
    public static double PINPOINT_X_POD_OFFSET_IN = -6.155960203155757;
    public static double PINPOINT_Y_POD_OFFSET_IN = 6.216929278035803;

    // =====================================================================
    // AUTONOMOUS GAME SEQUENCES
    // Poses are given for BLUE and mirrored across the field center for RED
    // (x' = 144 - x, y' = 144 - y, heading' = heading + 180).
    // These are placeholders - measure the real field positions on the robot!
    // =====================================================================
    public static double FIELD_SIZE_IN = 144.0;
    public static double AUTO_FALLBACK_DISTANCE_IN = 72.0;
    public static double AUTO_FEED_PER_BALL_MS = 180.0;
    public static double AUTO_SPINUP_TIMEOUT_MS = 3000.0;
    public static int AUTO_PRELOAD_BALLS = 1;
    public static int AUTO_CYCLE_BALLS = 3;
    public static int AUTO_CYCLES = 2;

    public static double[] AUTO_BALL_X = {47.0, 16.0};
    public static double[] AUTO_BALL_Y = {23.0, 47.0};
    public static double[] AUTO_BALL_HEADING_DEG = {90.0, 180.0};

    public static double AUTO_SHOOT_X = 47.0;
    public static double AUTO_SHOOT_Y = 40.0;
    public static double AUTO_SHOOT_HEADING_DEG = 90.0;

    // =====================================================================
    // LEGACY CONFIG (used by old Intake / Launcher / DriveShaper classes)
    // =====================================================================
    public static double INTAKE_POWER = 0.8;
    public static double INTAKE_REVERSE_POWER = -0.6;
    public static double INTAKE_FEED_POWER = 0.6;
    public static boolean INTAKE_REVERSED = false;
    public static int MAX_BALLS = 4;
    public static long REJECT_MS = 400;
    public static float COLOR_GAIN = 8.0f;
    public static double BALL_PRESENT_DISTANCE_CM = 4.0;
    public static double BALL_PRESENT_ALPHA = 0.3;
    public static double POLLEN_HUE_MIN = 40.0;
    public static double POLLEN_HUE_MAX = 80.0;
    public static double POLLEN_SATURATION_MIN = 0.4;

    public static double LAUNCHER_TICKS_PER_REV = 28.0;
    public static boolean LAUNCHER_LEFT_REVERSED = false;
    public static boolean LAUNCHER_RIGHT_REVERSED = true;
    public static double LAUNCHER_KV = 1.0 / 6000.0;
    public static double LAUNCHER_KS = 0.03;
    public static double LAUNCHER_KP = 0.0005;
    public static double LAUNCHER_DEFAULT_RPM = 3500.0;
    public static double LAUNCHER_MAX_RPM = 6000.0;
    public static double LAUNCHER_RPM_STEP = 100.0;
    public static double LAUNCHER_TOLERANCE_RPM = 75.0;
    public static long LAUNCHER_SETTLE_MS = 80;
    public static long FEED_MS = 180;
    public static double GATE_CLOSED = 0.99;
    public static double GATE_OPEN = 0.15;
    public static double HOOD_MIN = 0.0;
    public static double HOOD_MAX = 1.0;
    public static double HOOD_DEFAULT = 0.5;
    public static double HOOD_STEP = 0.05;

    public static double STICK_DEADZONE = 0.08;
    public static double DRIVE_EXPO = 0.6;
    public static double TURN_EXPO = 0.7;
    public static double TURN_SCALE = 0.85;
    public static double DRIVE_ACCEL = 4.0;
    public static double DRIVE_DECEL = 8.0;
    public static double TURN_ACCEL = 6.0;
    public static double TURN_DECEL = 12.0;
}
