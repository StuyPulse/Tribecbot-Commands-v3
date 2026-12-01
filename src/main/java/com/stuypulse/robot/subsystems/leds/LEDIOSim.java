/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.leds;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Volts;

import com.stuypulse.robot.subsystems.leds.LEDConstants.*;

import org.wpilib.hardware.led.AddressableLED;
import org.wpilib.hardware.led.AddressableLEDBuffer;

import com.ctre.phoenix6.signals.RGBWColor;

public class LEDIOSim implements LEDIO {
    private final AddressableLED led;
    private final AddressableLEDBuffer buffer;

    public boolean isInitialized = false;

    public LEDIOSim() {
        this.led = new AddressableLED(LEDDeviceIds.LED_PORT);
        this.buffer = new AddressableLEDBuffer(LEDSettings.LED_LENGTH);

        led.setLength(buffer.getLength());
        led.setData(buffer);
    }

    @Override
    public void updateInputs(LEDIOInputs inputs) {
        inputs.isConnected = true;
        inputs.supplyVoltage = Volts.of(12.0);
        inputs.fiveVRailVoltage = Volts.of(5.0);
        inputs.outputCurrentAmps = Amps.of(0.5);
        inputs.LEDTemperature = Celsius.of(25.0);
        inputs.hardwareFault = false;
        inputs.underVoltageFault = false;
    }

    public void applyOutputs(LEDIOOutputs outputs) {
        for (LEDPattern pattern : outputs.patterns) {
            RGBWColor color = pattern.color();

            int start = Math.max(pattern.start(), 0);
            int end = Math.min(pattern.end(), buffer.getLength() - 1);

            for (int i = start; i < end; i++) {
                buffer.setRGB(i, color.Red, color.Green, color.Blue);
            }
        }
    }
}
