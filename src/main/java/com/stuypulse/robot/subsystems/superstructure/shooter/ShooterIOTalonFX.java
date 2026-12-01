/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.shooter;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterConstants.*;

import com.ctre.phoenix6.hardware.TalonFX;

public class ShooterIOTalonFX extends ShooterIOBase {
    public ShooterIOTalonFX() {
        final TalonFX shooterLeader = new TalonFX(ShooterDeviceIds.MOTOR_LEAD, GlobalSettings.RIO);
        final TalonFX shooterFollower =
                new TalonFX(ShooterDeviceIds.MOTOR_FOLLOW, GlobalSettings.RIO);
        super(shooterLeader, shooterFollower);
    }
}
