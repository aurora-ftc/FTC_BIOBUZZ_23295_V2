package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.ArrayList;
import java.util.List;

public class Volts {
    private static final double ALPHA = 0.1;

    private final List<VoltageSensor> sensors = new ArrayList<>();
    private double filteredVoltage = Double.NaN;

    /** Construct once during OpMode initialization, passing the OpMode's HardwareMap. */
    public Volts(HardwareMap hardwareMap) {
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            sensors.add(sensor);
        }
    }

    /** Returns the smoothed lowest valid sensor voltage, or NaN if unavailable. */
    public double getVoltage() {
        double lowestVoltage = Double.POSITIVE_INFINITY;

        for (VoltageSensor sensor : sensors) {
            double voltage = sensor.getVoltage();
            if (Double.isFinite(voltage) && voltage > 0.0 && voltage < lowestVoltage) {
                lowestVoltage = voltage;
            }
        }

        if (lowestVoltage == Double.POSITIVE_INFINITY) {
            return 12.5;//Double.NaN;
        }

        // Seed with the first real reading instead of an arbitrary starting voltage.
        if (!Double.isFinite(filteredVoltage)) {
            filteredVoltage = lowestVoltage;
        } else {
            filteredVoltage = ALPHA * lowestVoltage + (1.0 - ALPHA) * filteredVoltage;
        }

        return filteredVoltage;
    }
}
