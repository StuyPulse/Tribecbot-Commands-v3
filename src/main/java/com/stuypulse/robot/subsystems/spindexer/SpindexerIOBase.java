/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.spindexer;

import com.stuypulse.robot.subsystems.spindexer.SpindexerConstants.*;

import org.wpilib.units.measure.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

public abstract class SpindexerIOBase implements SpindexerIO {
    private final TalonFX spindexerLeaderMotor;
    private final TalonFX spindexerFollowerMotor;

    private final DutyCycleOut spindexerController;
    private final Follower followerController;

    private final StatusSignal<Angle> spindexerLeaderPosition;
    private final StatusSignal<Current> spindexerLeaderSupplyCurrent;
    private final StatusSignal<Current> spindexerLeaderStatorCurrent;
    private final StatusSignal<Temperature> spindexerLeaderTemperature;
    private final StatusSignal<Voltage> spindexerLeaderAppliedVoltage;
    private final StatusSignal<AngularVelocity> spindexerLeaderVelocity;

    private final StatusSignal<Angle> spindexerFollowerPosition;
    private final StatusSignal<Current> spindexerFollowerSupplyCurrent;
    private final StatusSignal<Temperature> spindexerFollowerTemperature;
    private final StatusSignal<Current> spindexerFollowerStatorCurrent;
    private final StatusSignal<Voltage> spindexerFollowerAppliedVoltage;
    private final StatusSignal<AngularVelocity> spindexerFollowerVelocity;

    public SpindexerIOBase(TalonFX spindexerLeaderMotor, TalonFX spindexerFollowerMotor) {
        this.spindexerLeaderMotor = spindexerLeaderMotor;
        this.spindexerFollowerMotor = spindexerFollowerMotor;

        SpindexerMotorConfigs.SPINDEXER_MOTOR_CONFIG.configure(spindexerLeaderMotor);
        SpindexerMotorConfigs.SPINDEXER_MOTOR_CONFIG.configure(spindexerFollowerMotor);

        spindexerController = new DutyCycleOut(0);
        followerController =
                new Follower(spindexerLeaderMotor.getDeviceID(), MotorAlignmentValue.Aligned);

        spindexerFollowerMotor.setControl(followerController);

        spindexerLeaderPosition = spindexerLeaderMotor.getPosition();
        spindexerLeaderSupplyCurrent = spindexerLeaderMotor.getSupplyCurrent();
        spindexerLeaderStatorCurrent = spindexerLeaderMotor.getStatorCurrent();
        spindexerLeaderTemperature = spindexerLeaderMotor.getDeviceTemp();
        spindexerLeaderAppliedVoltage = spindexerLeaderMotor.getMotorVoltage();
        spindexerLeaderVelocity = spindexerLeaderMotor.getVelocity();

        spindexerFollowerPosition = spindexerFollowerMotor.getPosition();
        spindexerFollowerSupplyCurrent = spindexerFollowerMotor.getSupplyCurrent();
        spindexerFollowerStatorCurrent = spindexerFollowerMotor.getStatorCurrent();
        spindexerFollowerTemperature = spindexerFollowerMotor.getDeviceTemp();
        spindexerFollowerAppliedVoltage = spindexerFollowerMotor.getMotorVoltage();
        spindexerFollowerVelocity = spindexerFollowerMotor.getVelocity();
    }

    @Override
    public void updateInputs(SpindexerIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                spindexerLeaderPosition,
                spindexerLeaderSupplyCurrent,
                spindexerLeaderStatorCurrent,
                spindexerLeaderTemperature,
                spindexerLeaderAppliedVoltage,
                spindexerLeaderVelocity,
                spindexerFollowerPosition,
                spindexerFollowerSupplyCurrent,
                spindexerFollowerStatorCurrent,
                spindexerFollowerTemperature,
                spindexerFollowerAppliedVoltage,
                spindexerFollowerVelocity);

        inputs.spindexerLeaderMotorPosition = spindexerLeaderPosition.getValue();
        inputs.spindexerLeaderMotorSupplyCurrent = spindexerLeaderSupplyCurrent.getValue();
        inputs.spindexerLeaderMotorStatorCurrent = spindexerLeaderStatorCurrent.getValue();
        inputs.spindexerLeaderMotorTemperature = spindexerLeaderTemperature.getValue();
        inputs.spindexerLeaderMotorAppliedVoltage = spindexerLeaderAppliedVoltage.getValue();
        inputs.spindexerLeaderMotorVelocity = spindexerLeaderVelocity.getValue();

        inputs.spindexerFollowerMotorPosition = spindexerFollowerPosition.getValue();
        inputs.spindexerFollowerMotorSupplyCurrent = spindexerFollowerSupplyCurrent.getValue();
        inputs.spindexerFollowerMotorStatorCurrent = spindexerFollowerStatorCurrent.getValue();
        inputs.spindexerFollowerMotorTemperature = spindexerFollowerTemperature.getValue();
        inputs.spindexerFollowerMotorAppliedVoltage = spindexerFollowerAppliedVoltage.getValue();
        inputs.spindexerFollowerMotorVelocity = spindexerFollowerVelocity.getValue();
    }

    @Override
    public void applyOutputs(SpindexerIOOutputs outputs) {
        switch (outputs.spindexerMode) {
            case DUTY_CYCLE ->
                    spindexerLeaderMotor.setControl(
                            spindexerController.withOutput(outputs.spindexerLeaderDutyCycle));

            case STOP -> {
                spindexerLeaderMotor.stopMotor();
                spindexerFollowerMotor.stopMotor();

                spindexerFollowerMotor.setControl(followerController);
            }
        }
    }
}
