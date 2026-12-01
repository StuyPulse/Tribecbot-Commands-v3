/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.util.superstructure;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Radians;

import com.stuypulse.robot.constants.FieldConstants;
import com.stuypulse.robot.subsystems.superstructure.SuperstructureConstants.*;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants.*;
import com.stuypulse.robot.subsystems.swerve.Drive;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

import java.util.Optional;
import org.littletonrobotics.junction.Logger;

public class InterpolationCalculator {

    public static InterpolatingDoubleTreeMap distanceAngleInterpolator;
    public static InterpolatingDoubleTreeMap distanceRPMInterpolator;
    public static InterpolatingDoubleTreeMap distanceTOFInterpolator;

    public static InterpolatingDoubleTreeMap ferryingDistanceRPMInterpolator;
    public static InterpolatingDoubleTreeMap ferryingDistanceTOFInterpolator;

    private static Optional<InterpolatedShotInfo> cachedInterpolatedShotInfo = Optional.empty();
    private static Optional<InterpolatedFerryInfo> cachedInterpolatedFerryInfo = Optional.empty();

    public static void clearMemoized() {
        cachedInterpolatedShotInfo = Optional.empty();
        cachedInterpolatedFerryInfo = Optional.empty();
    }

    public static AngularVelocity getInterpolatedShotRPM() {
        if (cachedInterpolatedShotInfo.isEmpty()) {
            cachedInterpolatedShotInfo = Optional.of(interpolateShotInfo());
        }
        return cachedInterpolatedShotInfo.get().targetRPM();
    }

    public static Angle getInterpolatedShotAngle() {
        if (cachedInterpolatedShotInfo.isEmpty()) {
            cachedInterpolatedShotInfo = Optional.of(interpolateShotInfo());
        }
        return cachedInterpolatedShotInfo.get().targetHoodAngle();
    }

    public static AngularVelocity getInterpolatedFerryRPM() {
        if (cachedInterpolatedFerryInfo.isEmpty()) {
            cachedInterpolatedFerryInfo = Optional.of(interpolateFerryingInfo());
        }
        return cachedInterpolatedFerryInfo.get().targetRPM();
    }

    public static Angle getInterpolatedFerryAngle() {
        if (cachedInterpolatedFerryInfo.isEmpty()) {
            cachedInterpolatedFerryInfo = Optional.of(interpolateFerryingInfo());
        }
        return cachedInterpolatedFerryInfo.get().targetHoodAngle();
    }

    public record InterpolatedShotInfo(
            Angle targetHoodAngle, AngularVelocity targetRPM, double flightTimeSeconds) {}

    public record InterpolatedFerryInfo(
            Angle targetHoodAngle, AngularVelocity targetRPM, double flightTimeSeconds) {}

    static {
        distanceAngleInterpolator = new InterpolatingDoubleTreeMap();
        for (double[] pair : InterpolationConstants.DISTANCE_ANGLE_INTERPOLATION_VALUES) {
            distanceAngleInterpolator.put(pair[0], pair[1]);
        }

        distanceRPMInterpolator = new InterpolatingDoubleTreeMap();
        for (double[] pair : InterpolationConstants.DISTANCE_RPM_INTERPOLATION_VALUES) {
            distanceRPMInterpolator.put(pair[0], pair[1]);
        }

        distanceTOFInterpolator = new InterpolatingDoubleTreeMap();
        for (double[] pair : InterpolationConstants.DISTANCE_TOF_INTERPOLATION_VALUES) {
            distanceTOFInterpolator.put(pair[0], pair[1]);
        }

        ferryingDistanceRPMInterpolator = new InterpolatingDoubleTreeMap();
        for (double[] pair : InterpolationConstants.FERRY_DISTANCE_RPM_INTERPOLATION) {
            ferryingDistanceRPMInterpolator.put(pair[0], pair[1]);
        }

        ferryingDistanceTOFInterpolator = new InterpolatingDoubleTreeMap();
        for (double[] pair : InterpolationConstants.FERRY_TOF_INTERPOLATION) {
            ferryingDistanceTOFInterpolator.put(pair[0], pair[1]);
        }
    }

    public static InterpolatedShotInfo interpolateShotInfo() {
        Drive drive = Drive.getInstance();

        return interpolateShotInfo(drive.getTurretPose(), FieldConstants.HUB_CENTER);
    }

    public static InterpolatedShotInfo interpolateShotInfo(Pose2d turretPose, Pose2d targetPose) {
        Translation2d hubPose = targetPose.getTranslation();
        Translation2d currentPose = turretPose.getTranslation();

        double distanceMeters = currentPose.getDistance(hubPose);

        Angle targetAngle = Radians.of(distanceAngleInterpolator.get(distanceMeters));
        AngularVelocity targetRPM = RPM.of(distanceRPMInterpolator.get(distanceMeters));
        double flightTime = distanceTOFInterpolator.get(distanceMeters);

        return new InterpolatedShotInfo(targetAngle, targetRPM, flightTime);
    }

    public static InterpolatedFerryInfo interpolateFerryingInfo() {
        Drive drive = Drive.getInstance();
        Pose2d turretPose = drive.getTurretPose();
        Pose2d ferryPose = FieldConstants.getFerryZonePose(turretPose.getTranslation());

        return interpolateFerryingInfo(turretPose, ferryPose);
    }

    public static InterpolatedFerryInfo interpolateFerryingInfo(
            Pose2d turretPose, Pose2d targetPose) {
        Translation2d currentPose = turretPose.getTranslation();
        Translation2d ferryPose = targetPose.getTranslation();

        double distanceMeters = currentPose.getDistance(ferryPose);

        Angle targetAngle = HoodAngles.FERRY_ANGLE;
        AngularVelocity targetRPM = RPM.of(ferryingDistanceRPMInterpolator.get(distanceMeters));
        double flightTime = ferryingDistanceTOFInterpolator.get(distanceMeters);

        Logger.recordOutput("Superstructure/Interpolated Ferry Target Angle", targetAngle);
        Logger.recordOutput("Superstructure/Interpolated Ferry RPM", targetRPM);
        Logger.recordOutput("Superstructure/Interpolated Ferry TOF", flightTime);

        return new InterpolatedFerryInfo(targetAngle, targetRPM, flightTime);
    }
}
