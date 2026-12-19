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

    public static boolean HEADING_HOLD_DEFAULT = false;
    public static double HEADING_HOLD_KP = 1.2;
    public static double HEADING_HOLD_MAX_TURN = 0.4;
    public static double HEADING_HOLD_DEADBAND_DEG = 1.0;
    public static long HEADING_HOLD_DELAY_MS = 250;

    public static double START_X = 72.0;
    public static double START_Y = 9.0;
    public static double START_HEADING_DEG = 90.0;

    // ===================== Auto-aim (hold LT) =====================
    public static double ROBOT_AIM_KP = 0.02;
    public static double ROBOT_AIM_MAX_TURN = 0.5;
    public static double ROBOT_AIM_DEADBAND_DEG = 0.7;
    public static double READY_AIM_TOLERANCE_DEG = 1.5;
    public static double DISTANCE_FILTER_ALPHA = 0.3;

    // ===================== Outtake / flywheel =====================
    /**
     * false = bumpers set a POWER level (works without the outtake encoder).
     * true  = bumpers set a target RPM and the flywheel holds it with feed-forward + PID.
     *         Needs the outtake encoder plugged in and tuned gains (run "Byebye Outtake Tuner").
     */
    public static boolean USE_RPM_CONTROL = false;

    public static int OUTTAKE_MAX_LEVEL = 20;
    /** Power added per bumper press (power mode). */
    public static double OUTTAKE_STEP = 0.05;
    /** RPM added per bumper press (rpm mode). */
    public static double OUTTAKE_RPM_STEP = 250;

    /** Power mode only: how long after a power change the shot counts as "ready". */
    public static long SPINUP_MS = 1200;
    public static double SPINUP_RESET_DELTA = 0.03;

    /** Encoder ticks per FLYWHEEL revolution (bare goBILDA 6000rpm = 28; multiply by gearing). */
    public static double FLYWHEEL_TICKS_PER_REV = 28.0;
    public static double FLYWHEEL_KV = 1.0 / 6000.0;
    public static double FLYWHEEL_KS = 0.0;
    public static double FLYWHEEL_KP = 0.0004;
    public static double FLYWHEEL_KI = 0.0;
    public static double FLYWHEEL_KD = 0.0;

    // ===================== Shot table (used while aiming with LT) =====================
    // Distance to the goal (inches) -> flywheel power / rpm and hood servo position.
    // Fill these in from the "SHOT d=... power=... hood=..." lines logged with gamepad2 X.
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
    public static double RAMP_POS_A = 0.2;
    public static double RAMP_POS_B = 0.4;
    public static double MANUTA_POS_A = 0.4;
    public static double MANUTA_POS_B = 0.2;
    public static double ANGLE_START = 0.6;
    public static double ANGLE_STEP = 0.02;
    public static double ANGLE_MIN = 0.0;
    public static double ANGLE_MAX = 1.0;
    // Before INIT, measure both servo commands at turret left 10 deg, forward, right 10 deg.
    // These are paired mechanical poses. Never assume mirrored or identical gear ratios.
    public static boolean ENABLE_TURRET = false;
    public static String LEFT_GEARBOX = "gearboxl", RIGHT_GEARBOX = "gearboxr";
    public static double[] LEFT_POSES = {-1, -1, -1};
    public static double[] RIGHT_POSES = {-1, -1, -1};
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
