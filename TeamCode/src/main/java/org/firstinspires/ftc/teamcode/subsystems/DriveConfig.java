package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class DriveConfig {
    public static boolean FRONT_LEFT_REVERSED = true;
    public static boolean FRONT_RIGHT_REVERSED = true;
    public static boolean BACK_LEFT_REVERSED = true;
    public static boolean BACK_RIGHT_REVERSED = false;

    public static double INPUT_ROTATION_DEG = 0.0;
    public static boolean STRAFE_REVERSED = false;
    public static boolean TURN_REVERSED = false;
    public static boolean USE_PANELS_GAMEPAD = true;
    public static boolean USE_KEYBOARD = true;
    public static int KEYBOARD_PORT = 8090;

    public static double DEADZONE = 0.05;
    public static double DRIFT_TURN_POWER = 0.5;
    public static double SLOW_SCALE = 0.4;
    public static double TRIGGER_THRESHOLD = 0.3;

    public static boolean FIELD_HEADING_REVERSED = false;
    public static long FIELD_HEADING_SETTLE_MS = 300;

    public static double MOTOR_TEST_POWER = 0.3;
}
