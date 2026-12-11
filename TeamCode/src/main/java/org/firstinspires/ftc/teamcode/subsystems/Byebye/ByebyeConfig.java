package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class ByebyeConfig {
    public static String INTAKE_MOTOR = "intake";
    public static String INTAKE_COLOR_SENSOR = "sensor_color";
    public static String LAUNCHER_LEFT_MOTOR = "launcher_left";
    public static String LAUNCHER_RIGHT_MOTOR = "launcher_right";
    public static String GATE_SERVO = "gate";
    public static String HOOD_SERVO = "hood";
    public static String LIMELIGHT = "limelight";

    public static double NOMINAL_VOLTAGE = 12.0;
    public static long VOLTAGE_READ_INTERVAL_MS = 250;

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

    public static boolean USE_SHOT_TABLE = false;
    public static double[] SHOT_DISTANCES_IN = {24.0, 48.0, 72.0, 96.0};
    public static double[] SHOT_RPMS = {3000.0, 3400.0, 3800.0, 4200.0};
    public static double[] SHOT_HOODS = {0.3, 0.4, 0.5, 0.6};

    public static int LIMELIGHT_PIPELINE = 0;
    public static int LIMELIGHT_POLL_HZ = 100;
    public static boolean AIM_WITH_LIMELIGHT = false;
    public static double LIMELIGHT_AIM_KP = 0.02;

    public static double START_X = 72.0;
    public static double START_Y = 72.0;
    public static double START_HEADING_DEG = 90.0;
    public static double DRIVER_FORWARD_DEG = 90.0;
    public static double TARGET_X = 72.0;
    public static double TARGET_Y = 72.0;
    public static double AIM_KP = 1.2;
    public static double AIM_MAX_TURN = 0.6;
    public static double SLOW_MODE_SCALE = 0.4;
    public static double STICK_DEADZONE = 0.05;
    public static double DRIVE_EXPO = 0.6;
    public static double TURN_EXPO = 0.7;
    public static double TURN_SCALE = 0.85;
    public static double DRIVE_ACCEL = 4.0;
    public static double DRIVE_DECEL = 8.0;
    public static double TURN_ACCEL = 6.0;
    public static double TURN_DECEL = 12.0;
    public static boolean HEADING_HOLD = true;
    public static double HEADING_HOLD_KP = 1.5;
    public static long HEADING_HOLD_DELAY_MS = 200;
    public static double TRIGGER_THRESHOLD = 0.3;
}
