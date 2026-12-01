/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.handoff;

import static org.wpilib.units.Units.*;

import org.wpilib.units.measure.*;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface HandoffIO {
    @AutoLog
    public static class HandoffIOInputs {
        public Current motorLeadSupplyCurrent = Amps.zero();
        public Current motorLeadStatorCurrent = Amps.zero();
        public Temperature motorLeadTemperature = Celsius.zero();
        public AngularVelocity motorLeadVelocity = DegreesPerSecond.zero();
        public Voltage motorLeadAppliedVoltage = Volts.zero();

        public Current motorFollowSupplyCurrent = Amps.zero();
        public Current motorFollowStatorCurrent = Amps.zero();
        public Temperature motorFollowTemperature = Celsius.zero();
        public AngularVelocity motorFollowVelocity = DegreesPerSecond.zero();
        public Voltage motorFollowAppliedVoltage = Volts.zero();
    }

    public enum HandoffIOOutputMode {
        DUTY_CYCLE,
        STOP
    }

    public static class HandoffIOOutputs {
        @AutoLogOutput(key = "Handoff/Output Mode")
        public HandoffIOOutputMode handoffMode = HandoffIOOutputMode.DUTY_CYCLE;

        @AutoLogOutput(key = "Handoff/ Target Duty Cycle")
        public double handoffDutyCycle = 0.0;
    }

    public default void updateInputs(HandoffIOInputs inputs) {}

    public default void applyOutputs(HandoffIOOutputs outputs) {}
}
