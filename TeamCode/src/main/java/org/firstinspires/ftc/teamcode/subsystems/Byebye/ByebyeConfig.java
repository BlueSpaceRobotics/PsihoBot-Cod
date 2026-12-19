package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.bylazar.configurables.annotations.Configurable;

/**
 * All tunable numbers for the Byebye robot. Every field can be changed live from Panels
 * while an OpMode runs. Values reset to what's written here when the app restarts, so copy
 * the good ones back into this file.
 */
@Configurable
public class ByebyeConfig {
    public static double validVoltage(double reading) {
        return Double.isFinite(reading) && reading >= 6 && reading <= 18 ? reading : 12.0;
    }


    // ===================== Battery =====================
    /** Power values are "power at this voltage"; they get scaled up as the battery drains. */
    public static double NOMINAL_VOLTAGE = 12.0;
    public static long VOLTAGE_READ_INTERVAL_MS = 250;

    // ===================== Control Hub (HubEnhancer) =====================
    /** Run the hub I2C buses at 400 kHz (IMU, distance sensor, Pinpoint) for faster loops. */
    public static boolean I2C_FAST_MODE = false;
    /** Show alliance color / ready-to-shoot on the hub's LED. */
    public static boolean HUB_LED_STATUS = true;

    // ===================== Driving =====================
    public static double STICK_DEADZONE = 0.08;
    public static double TRIGGER_THRESHOLD = 0.5;
    public static double DRIVE_EXPO = 1.5;
    public static double TURN_EXPO = 1.5;
    public static double SLOW_MODE_SCALE = 0.4;
    public static boolean ROTATE_POSITIVE_IS_CLOCKWISE = true;
    public static boolean DRIVE_VOLTAGE_COMP = true;
    public static double DRIVE_MAX_VOLTAGE_BOOST = 1.25;

    public static boolean HEADING_HOLD_DEFAULT = true;
    public static double HEADING_HOLD_KP = 1.2;
    public static double HEADING_HOLD_KI = 0.0;
    public static double HEADING_HOLD_KD = 0.08;
    public static double HEADING_HOLD_MAX_TURN = 0.4;
    public static double HEADING_HOLD_DEADBAND_DEG = 1.0;
    public static long HEADING_HOLD_DELAY_MS = 250;

    public static double START_X = 72.0;
    public static double START_Y = 9.0;
    public static double START_HEADING_DEG = 90.0;

    // ===================== Auto-aim (hold L2) =====================
    public static double ROBOT_AIM_KP = 0.02;
    public static double ROBOT_AIM_MAX_TURN = 0.5;
    public static double ROBOT_AIM_DEADBAND_DEG = 0.7;
    public static double READY_AIM_TOLERANCE_DEG = 1.5;
    public static double DISTANCE_FILTER_ALPHA = 0.3;

    // ===================== Outtake / flywheel =====================
    /**
     * false = L1/R1 set a POWER level (works without the outtake encoder).
     * true  = L1/R1 set a target RPM and the flywheel holds it with feed-forward + PID.
     *         Needs the outtake encoder plugged in and tuned gains (run "Byebye Outtake Tuner").
     */
    public static boolean USE_RPM_CONTROL = true;

    public static int OUTTAKE_MAX_LEVEL = 20;
    /** Power added per L1/R1 press (power mode). */
    public static double OUTTAKE_STEP = 0.05;
    /** RPM added per L1/R1 press (rpm mode). */
    public static double OUTTAKE_RPM_STEP = 250;

    /** Power mode only: how long after a power change the shot counts as "ready". */
    public static long SPINUP_MS = 1200;
    public static double SPINUP_RESET_DELTA = 0.03;

    /** Encoder ticks per FLYWHEEL revolution (bare goBILDA 6000rpm = 28; multiply by gearing). */
    public static double FLYWHEEL_TICKS_PER_REV = 28.0;
    public static double FLYWHEEL_KV = 1.0 / 6000.0;
    public static double FLYWHEEL_KS = 0.03;
    public static double FLYWHEEL_KP = 0.0004;
    public static double FLYWHEEL_KI = 0.00005;
    public static double FLYWHEEL_KD = 0.00001;

    // ===================== Shot table (used while aiming with L2) =====================
    // Distance to the goal (inches) -> flywheel power / rpm and hood servo position.
    // Fill these in from the "SHOT d=... power=... hood=..." lines logged with Pad2 Square.
    public static double[] SHOT_DIST_IN = {36, 60, 84, 108};
    public static double[] SHOT_POWER   = {0.70, 0.72, 0.76, 0.80};
    public static double[] SHOT_RPM     = {3000, 3300, 3700, 4100};
    public static double[] SHOT_HOOD    = {0.60, 0.60, 0.60, 0.60};

    // ===================== Transfer =====================
    public static double INTAKE_FRONT = -1.0;
    public static double INTAKE_BACK = -1.0;
    public static double REVERSE_FRONT = 0.5;
    public static double REVERSE_BACK = 1.0;
    public static double SENSOR_STOP_MM = 20;
    public static int SENSOR_CONFIRM_READS = 2;

    // ===================== Servos =====================
    public static double RAMP_POS_A = 0.5;
    public static double RAMP_POS_B = 0.0;
    public static double MANUTA_POS_A = 0.4;
    public static double MANUTA_POS_B = 0.2;
    public static boolean ENABLE_UNGHI_SERVO = false;
    public static double ANGLE_START = 0.6;
    public static double ANGLE_STEP = 0.02;
    public static double ANGLE_MIN = 0.0;
    public static double ANGLE_MAX = 1.0;
    // Basket relative to the starting turret pivot, inches forward and left.
    // INIT D-pad adjustments are per run (1 in, or 10 in with R1).
    public static double BLUE_FORWARD_IN = 60, BLUE_LEFT_IN = 24;
    public static double RED_FORWARD_IN = 60, RED_LEFT_IN = -24;

    // ===================== Field Coordinates & Goal Poses =====================
    // FTC field coordinates (inches, origin at field center (0,0), CCW heading positive).
    // Matches Limelight .fmap field coordinates. Set USE_FIELD_GOAL_COORDS = true once
    // exact goal coordinates (and fallback start poses if no tag is seen in INIT) are entered.
    public static boolean USE_FIELD_GOAL_COORDS = false;
    public static double BLUE_GOAL_X_IN = 0.0, BLUE_GOAL_Y_IN = 0.0;
    public static double RED_GOAL_X_IN = 0.0, RED_GOAL_Y_IN = 0.0;
    public static double BLUE_START_X_IN = 0.0, BLUE_START_Y_IN = 0.0, BLUE_START_HEADING_DEG = 0.0;
    public static double RED_START_X_IN = 0.0, RED_START_Y_IN = 0.0, RED_START_HEADING_DEG = -180.0;

    // ===================== Turret & Camera Mount Geometry =====================
    // Offsets relative to robot center (inches, +forward / +left) and turret pivot.
    // CAMERA_YAW_OFFSET_DEG is +CCW relative to the turret forward axis.
    public static double TURRET_OFFSET_FORWARD_IN = 0.0, TURRET_OFFSET_LEFT_IN = 0.0;
    public static double TURRET_ZERO_OFFSET_DEG = 0.0;
    public static double CAMERA_OFFSET_FORWARD_IN = 0.0, CAMERA_OFFSET_LEFT_IN = 0.0;
    public static double CAMERA_YAW_OFFSET_DEG = 0.0;

    // ===================== Limelight Field Localization & Odom Verification =====================
    public static boolean ENABLE_LIMELIGHT_LOCALIZATION = false;
    public static boolean LIMELIGHT_AUTO_CORRECT_ODOM = false;
    public static int LIMELIGHT_INIT_MIN_TAGS = 1;
    public static int LIMELIGHT_MIN_TAGS_FOR_HEADING = 2;
    public static double LIMELIGHT_MAX_DIST_IN = 144.0;
    public static double LIMELIGHT_SINGLE_TAG_MAX_DIST_IN = 96.0;
    public static double LIMELIGHT_MIN_AREA = 0.08;
    public static double LIMELIGHT_SINGLE_TAG_MIN_AREA = 0.25;
    public static double LIMELIGHT_MAX_OMEGA_DEG_S = 90.0;
    public static double LIMELIGHT_MAX_SPEED_IN_S = 60.0;
    public static double LIMELIGHT_MAX_TURRET_SLEW_DEG_S = 30.0;
    public static double LIMELIGHT_FIELD_HALF_LIMIT_IN = 78.0;
    public static double ODOM_VERIFY_TOLERANCE_IN = 2.0;
    public static double ODOM_VERIFY_HEADING_DEG = 3.0;
    public static double LIMELIGHT_CORRECT_DEADBAND_IN = 0.5;
    public static double LIMELIGHT_CORRECT_HEADING_DEADBAND_DEG = 1.0;
    public static double LIMELIGHT_BLEND_SINGLE_TAG = 0.30;
    public static double LIMELIGHT_BLEND_MULTI_TAG = 0.55;
    public static double LIMELIGHT_SNAP_THRESHOLD_IN = 18.0;
    public static int LIMELIGHT_CONFIRM_FRAMES = 3;
    public static int LIMELIGHT_SNAP_CONFIRM_FRAMES = 5;
    public static long LIMELIGHT_CORRECT_INTERVAL_MS = 250;
    public static long LIMELIGHT_VERIFY_TIMEOUT_MS = 2000;

    public static double PAIRED_LIMIT_DEG = 53, PAIRED_RATE_DEG_S = 120;
    /** Hard wire-protection limits (~3.5 deg to ~298 deg on a 355 deg servo). */
    public static double TURRET_MIN_POS = 0.01;
    public static double TURRET_MAX_POS = 0.84;
    // Measure both servo commands at left limit, forward and right limit.
    // These are paired mechanical poses. Never assume mirrored or identical gear ratios.
    public static boolean ENABLE_TURRET = true;
    public static String LEFT_GEARBOX = "gearboxl", RIGHT_GEARBOX = "gearboxr";
    /** Straight-forward hold position (over intake, Photo 2) for both gearboxes. */
    public static double OLD_TURRET_FORWARD_POS = 0.160;
    public static double[] LEFT_POSES = {0.010, 0.160, 0.310};
    public static double[] RIGHT_POSES = {0.010, 0.160, 0.310};
    // Sign of the camera error when the target is to the right.
    public static int TURRET_SIGN = 1;
    public static int RED_AIM_ID = -1, BLUE_AIM_ID = -1;
    public static double AIM_OFFSET_DEG = 0;
    public static double CAMERA_PITCH_DEG = 30;
    public static double RANGE_OFFSET_IN = 0;

    // ===================== Shared drive helpers =====================
    // Used by DriveShaper (Drive_Outtake / Field_Drive OpModes), NOT by the Byebye TeleOp.
    public static double SHAPER_STICK_DEADZONE = 0.05;
    public static double SHAPER_DRIVE_EXPO = 0.6;
    public static double SHAPER_TURN_EXPO = 0.7;
    public static double SHAPER_TURN_SCALE = 0.85;
    public static double SHAPER_DRIVE_ACCEL = 4.0;
    public static double SHAPER_DRIVE_DECEL = 8.0;
    public static double SHAPER_TURN_ACCEL = 6.0;
    public static double SHAPER_TURN_DECEL = 12.0;
}
