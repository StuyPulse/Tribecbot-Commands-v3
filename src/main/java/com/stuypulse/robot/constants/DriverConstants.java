/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.constants;

import static org.wpilib.units.Units.*;

import org.wpilib.units.measure.*;

public interface DriverConstants {
    public interface DriverSettings {
        int INDEX = 0;
        Time BUZZ_TIME = Seconds.of(1.0);
        double BUZZ_INTENSITY = 1.0;
    }

    public interface DriverDriveSettings {
        double DEADBAND = 0.05;
        double RC = 0.05;
        int POWER = 2;
    }

    public interface DriverTurnSettings {
        double DEADBAND = 0.05;
        double RC = 0.05;
        int POWER = 2;
    }
}
