/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.handoff;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.handoff.HandoffConstants.*;

import com.ctre.phoenix6.hardware.TalonFX;

public class HandoffIOTalonFX extends HandoffIOBase {
    public HandoffIOTalonFX() {
        final TalonFX handoffLeaderMotor =
                new TalonFX(HandoffDeviceIds.LEADER_MOTOR, GlobalSettings.RIO);
        final TalonFX handoffFollowerMotor =
                new TalonFX(HandoffDeviceIds.FOLLOWER_MOTOR, GlobalSettings.RIO);
        super(handoffLeaderMotor, handoffFollowerMotor);
    }
}
