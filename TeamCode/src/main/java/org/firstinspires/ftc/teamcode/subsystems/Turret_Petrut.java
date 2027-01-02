package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;

public class Turret_Petrut {
    private Servo gearboxleft, gearboxright;
    private final double kP = 0.0001;
    private final double kD = 0;
    private double goalX = 0;
    private double lastError = 0;
    private double angleTolerance = 0.2;


}
