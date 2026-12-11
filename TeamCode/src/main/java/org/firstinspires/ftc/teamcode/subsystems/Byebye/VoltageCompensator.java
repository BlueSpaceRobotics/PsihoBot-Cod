package org.firstinspires.ftc.teamcode.subsystems.Byebye;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

public class VoltageCompensator {
    private final List<VoltageSensor> sensors;
    private final ElapsedTime readTimer = new ElapsedTime();
    private double voltage = 12.0;

    public VoltageCompensator(HardwareMap hardwareMap) {
        sensors = hardwareMap.getAll(VoltageSensor.class);
        read();
    }

    public void update() {
        if (readTimer.milliseconds() >= ByebyeConfig.VOLTAGE_READ_INTERVAL_MS) {
            read();
        }
    }

    private void read() {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : sensors) {
            double v = sensor.getVoltage();
            if (v > 0) {
                lowest = Math.min(lowest, v);
            }
        }
        if (!Double.isInfinite(lowest)) {
            voltage = lowest;
        }
        readTimer.reset();
    }

    public double getVoltage() {
        return voltage;
    }

    public double factor() {
        return ByebyeConfig.NOMINAL_VOLTAGE / Math.max(voltage, 6.0);
    }

    public double scale(double power) {
        return Range.clip(power * factor(), -1.0, 1.0);
    }
}
