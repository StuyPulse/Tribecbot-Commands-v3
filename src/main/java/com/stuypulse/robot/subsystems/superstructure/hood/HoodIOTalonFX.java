/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.hood;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants.*;

import com.ctre.phoenix6.hardware.TalonFX;

public class HoodIOTalonFX extends HoodIOBase {
    public HoodIOTalonFX() {
        final TalonFX hoodMotor = new TalonFX(HoodDeviceIds.MOTOR, GlobalSettings.RIO);
        super(hoodMotor);
    }
}
