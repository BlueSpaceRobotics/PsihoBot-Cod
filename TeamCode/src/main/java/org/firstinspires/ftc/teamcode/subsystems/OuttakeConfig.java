package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class OuttakeConfig {
    public static String OUTTAKE_MOTOR_NAME = "outtake";
    public static String ANGLE_SERVO_NAME = "servo";
    public static boolean OUTTAKE_REVERSED = false;
    public static boolean VOLTAGE_COMPENSATION = true;

    public static double START_POWER = 0.5;
    public static double POWER_STEP = 0.05;
    public static double SERVO_STEP = 0.1;
    public static double SERVO_START = 0.6;
    public static double SERVO_MIN = 0.0;
    public static double SERVO_MAX = 1.0;

    public static double START_X = 72.0;
    public static double START_Y = 9.0;
    public static double START_HEADING_DEG = 90.0;
}
