/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.intake;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.intake.IntakeConstants.*;

import com.ctre.phoenix6.hardware.TalonFX;

public class IntakeIOTalonFX extends IntakeIOBase {
    public IntakeIOTalonFX() {
        final TalonFX pivotMotor = new TalonFX(IntakeDeviceIds.PIVOT_MOTOR, GlobalSettings.RIO);
        final TalonFX rollerLeaderMotor =
                new TalonFX(IntakeDeviceIds.ROLLER_LEADER_MOTOR, GlobalSettings.RIO);
        final TalonFX rollerFollowerMotor =
                new TalonFX(IntakeDeviceIds.ROLLER_FOLLOWER_MOTOR, GlobalSettings.RIO);
        super(pivotMotor, rollerLeaderMotor, rollerFollowerMotor);
    }
}
