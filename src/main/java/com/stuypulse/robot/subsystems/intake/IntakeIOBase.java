/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.intake;

import com.stuypulse.robot.subsystems.intake.IntakeConstants.*;

import org.wpilib.units.measure.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

public abstract class IntakeIOBase implements IntakeIO {
    private final TalonFX pivotMotor;
    private final TalonFX rollerLeaderMotor;
    private final TalonFX rollerFollowerMotor;

    private final DutyCycleOut rollerLeaderController;
    private final Follower rollerFollowerController;
    private final PositionVoltage pivotPositionController;
    private final TorqueCurrentFOC pivotPushdownController;
    private final VoltageOut pivotVoltageController;

    private final StatusSignal<Angle> pivotPosition;
    private final StatusSignal<Current> pivotSupplyCurrent;
    private final StatusSignal<Current> pivotStatorCurrent;
    private final StatusSignal<Temperature> pivotTemperature;
    private final StatusSignal<Voltage> pivotAppliedVoltage;
    private final StatusSignal<AngularVelocity> pivotVelocity;

    private final StatusSignal<Angle> rollerLeaderPosition;
    private final StatusSignal<Current> rollerLeaderSupplyCurrent;
    private final StatusSignal<Current> rollerLeaderStatorCurrent;
    private final StatusSignal<Temperature> rollerLeaderTemperature;
    private final StatusSignal<Voltage> rollerLeaderAppliedVoltage;
    private final StatusSignal<AngularVelocity> rollerLeaderVelocity;

    private final StatusSignal<Angle> rollerFollowerPosition;
    private final StatusSignal<Current> rollerFollowerSupplyCurrent;
    private final StatusSignal<Current> rollerFollowerStatorCurrent;
    private final StatusSignal<Temperature> rollerFollowerTemperature;
    private final StatusSignal<Voltage> rollerFollowerAppliedVoltage;
    private final StatusSignal<AngularVelocity> rollerFollowerVelocity;

    public IntakeIOBase(
            TalonFX pivotMotor, TalonFX rollerLeaderMotor, TalonFX rollerFollowerMotor) {
        this.pivotMotor = pivotMotor;
        this.rollerLeaderMotor = rollerLeaderMotor;
        this.rollerFollowerMotor = rollerFollowerMotor;

        IntakeMotorConfigs.PIVOT_MOTOR_CONFIG.configure(pivotMotor);
        IntakeMotorConfigs.ROLLER_MOTOR_CONFIG.configure(rollerLeaderMotor);
        IntakeMotorConfigs.ROLLER_MOTOR_CONFIG.configure(rollerFollowerMotor);

        rollerLeaderController = new DutyCycleOut(0).withEnableFOC(true);
        rollerFollowerController =
                new Follower(rollerLeaderMotor.getDeviceID(), MotorAlignmentValue.Opposed);
        pivotPositionController = new PositionVoltage(0).withEnableFOC(true);
        pivotPushdownController = new TorqueCurrentFOC(0);
        pivotVoltageController = new VoltageOut(0).withEnableFOC(true);

        rollerFollowerMotor.setControl(rollerFollowerController);
        pivotMotor.setPosition(IntakeSettings.PIVOT_STOW_ANGLE);

        pivotPosition = pivotMotor.getPosition();
        pivotSupplyCurrent = pivotMotor.getSupplyCurrent();
        pivotStatorCurrent = pivotMotor.getStatorCurrent();
        pivotTemperature = pivotMotor.getDeviceTemp();
        pivotAppliedVoltage = pivotMotor.getMotorVoltage();
        pivotVelocity = pivotMotor.getVelocity();

        rollerLeaderPosition = rollerLeaderMotor.getPosition();
        rollerLeaderSupplyCurrent = rollerLeaderMotor.getSupplyCurrent();
        rollerLeaderStatorCurrent = rollerLeaderMotor.getStatorCurrent();
        rollerLeaderTemperature = rollerLeaderMotor.getDeviceTemp();
        rollerLeaderAppliedVoltage = rollerLeaderMotor.getMotorVoltage();
        rollerLeaderVelocity = rollerLeaderMotor.getVelocity();

        rollerFollowerPosition = rollerFollowerMotor.getPosition();
        rollerFollowerSupplyCurrent = rollerFollowerMotor.getSupplyCurrent();
        rollerFollowerStatorCurrent = rollerFollowerMotor.getStatorCurrent();
        rollerFollowerTemperature = rollerFollowerMotor.getDeviceTemp();
        rollerFollowerAppliedVoltage = rollerFollowerMotor.getMotorVoltage();
        rollerFollowerVelocity = rollerFollowerMotor.getVelocity();
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                pivotPosition,
                pivotSupplyCurrent,
                pivotStatorCurrent,
                pivotTemperature,
                pivotAppliedVoltage,
                pivotVelocity,
                rollerLeaderPosition,
                rollerLeaderSupplyCurrent,
                rollerLeaderStatorCurrent,
                rollerLeaderTemperature,
                rollerLeaderAppliedVoltage,
                rollerLeaderVelocity,
                rollerFollowerPosition,
                rollerFollowerSupplyCurrent,
                rollerFollowerStatorCurrent,
                rollerFollowerTemperature,
                rollerFollowerAppliedVoltage,
                rollerFollowerVelocity);

        inputs.pivotMotorPosition = pivotPosition.getValue();
        inputs.pivotMotorSupplyCurrent = pivotSupplyCurrent.getValue();
        inputs.pivotMotorStatorCurrent = pivotStatorCurrent.getValue();
        inputs.pivotMotorTemperature = pivotTemperature.getValue();
        inputs.pivotMotorAppliedVoltage = pivotAppliedVoltage.getValue();
        inputs.pivotMotorVelocity = pivotVelocity.getValue();

        inputs.rollerLeaderMotorPosition = rollerLeaderPosition.getValue();
        inputs.rollerLeaderMotorSupplyCurrent = rollerLeaderSupplyCurrent.getValue();
        inputs.rollerLeaderMotorStatorCurrent = rollerLeaderStatorCurrent.getValue();
        inputs.rollerLeaderMotorTemperature = rollerLeaderTemperature.getValue();
        inputs.rollerLeaderMotorAppliedVoltage = rollerLeaderAppliedVoltage.getValue();
        inputs.rollerLeaderMotorVelocity = rollerLeaderVelocity.getValue();

        inputs.rollerFollowerMotorPosition = rollerFollowerPosition.getValue();
        inputs.rollerFollowerMotorSupplyCurrent = rollerFollowerSupplyCurrent.getValue();
        inputs.rollerFollowerMotorStatorCurrent = rollerFollowerStatorCurrent.getValue();
        inputs.rollerFollowerMotorTemperature = rollerFollowerTemperature.getValue();
        inputs.rollerFollowerMotorAppliedVoltage = rollerFollowerAppliedVoltage.getValue();
        inputs.rollerFollowerMotorVelocity = rollerFollowerVelocity.getValue();
    }

    @Override
    public void seedPivotPosition(Angle position) {
        pivotMotor.setPosition(position);
    }

    @Override
    public void applyOutputs(IntakeIOOutputs outputs) {
        switch (outputs.pivotMode) {
            case POSITION ->
                    pivotMotor.setControl(
                            pivotPositionController.withPosition(outputs.pivotTargetPosition));

            case TORQUE_CURRENT ->
                    pivotMotor.setControl(
                            pivotPushdownController.withOutput(outputs.pivotTargetTorqueCurrent));

            case VOLTAGE ->
                    pivotMotor.setControl(
                            pivotVoltageController.withOutput(outputs.pivotTargetVoltage));

            case STOP -> pivotMotor.stopMotor();
        }

        switch (outputs.rollerMode) {
            case DUTY_CYCLE ->
                    rollerLeaderMotor.setControl(
                            rollerLeaderController.withOutput(outputs.rollerTargetDutyCycle));

            case STOP -> {
                rollerLeaderMotor.stopMotor();
                rollerFollowerMotor.stopMotor();
                rollerFollowerMotor.setControl(rollerFollowerController);
            }
        }
    }
}
