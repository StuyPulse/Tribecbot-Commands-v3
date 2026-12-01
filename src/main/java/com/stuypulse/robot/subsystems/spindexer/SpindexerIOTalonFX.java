/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.spindexer;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.spindexer.SpindexerConstants.*;

import com.ctre.phoenix6.hardware.TalonFX;

public class SpindexerIOTalonFX extends SpindexerIOBase {
    public SpindexerIOTalonFX() {
        final TalonFX spindexerLeaderMotor =
                new TalonFX(SpindexerDeviceIds.LEADER_MOTOR, GlobalSettings.RIO);
        final TalonFX spindexerFollowerMotor =
                new TalonFX(SpindexerDeviceIds.FOLLOWER_MOTOR, GlobalSettings.RIO);
        super(spindexerLeaderMotor, spindexerFollowerMotor);
    }
}
