/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.util.superstructure;

import static org.wpilib.units.Units.*;

import com.stuypulse.robot.Robot;
import com.stuypulse.robot.constants.FieldConstants;
import com.stuypulse.robot.subsystems.superstructure.SuperstructureConstants.*;
import com.stuypulse.robot.subsystems.superstructure.hood.Hood;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants.*;
import com.stuypulse.robot.subsystems.superstructure.shooter.Shooter;
import com.stuypulse.robot.subsystems.superstructure.turret.Turret;
import com.stuypulse.robot.subsystems.swerve.Drive;
import com.stuypulse.robot.util.superstructure.InterpolationCalculator.InterpolatedFerryInfo;
import com.stuypulse.robot.util.superstructure.InterpolationCalculator.InterpolatedShotInfo;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.smartdashboard.FieldObject2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.measure.*;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

public class SOTMCalculator {
    public static LoggedNetworkBoolean accountForAccel =
            new LoggedNetworkBoolean("/Tunable/Superstructure/SOTM/account for accel", false);

    public static final double g = 9.81;

    public static MoveSolution hubSol;
    public static MoveSolution ferrySol;

    private static FieldObject2d hubPose2d;
    private static FieldObject2d virtualHubPose2d;
    private static FieldObject2d futureTurretPose2d;

    private static FieldObject2d ferryPose2d;
    private static FieldObject2d virtualFerryPose2d;

    public record MoveSolution(
            Angle targetHoodAngle,
            Angle targetTurretAngle,
            AngularVelocity targetShooterRPM,
            Pose2d virtualPose,
            double flightTime) {}

    static {
        hubSol =
                new MoveSolution(
                        Hood.getInstance().getHoodAngle(),
                        Turret.getInstance().getTurretYaw().getMeasure(),
                        Shooter.getInstance().getShooterVelocity(),
                        FieldConstants.HUB_CENTER,
                        0.0);

        ferrySol =
                new MoveSolution(
                        Hood.getInstance().getHoodAngle(),
                        Turret.getInstance().getTurretYaw().getMeasure(),
                        Shooter.getInstance().getShooterVelocity(),
                        FieldConstants.getFerryZonePose(
                                Drive.getInstance().getPose().getTranslation()),
                        0.0);

        hubPose2d = FieldConstants.FIELD2D.getObject("hubPose");
        virtualHubPose2d = FieldConstants.FIELD2D.getObject("virtualHubPose");

        ferryPose2d = FieldConstants.FIELD2D.getObject("ferryPose");
        virtualFerryPose2d = FieldConstants.FIELD2D.getObject("virtualFerryPose");

        futureTurretPose2d = FieldConstants.FIELD2D.getObject("futureTurretPose");
    }

    public static MoveSolution solveSOTM(
            Pose2d turretPose,
            Pose2d targetPose,
            Rotation2d robotHeading,
            double vTurretX,
            double vTurretY,
            int maxIterations,
            double timeTolerance) {

        /*
        Start with v_ball * flightTime = distanceToTargetPose.

        We know that v_ball = v_robot + v_shooter, so
        (v_robot + v_shooter) * flightTime = distanceToTargetPose

        Rearranging, we can get
        (v_shooter) * flight_time = distanceToTargetPose - v_robot * flightTime

        So we can instead shoot at a virtual pose and treat the robot as stationary:
        distanceToVirtualPose = distanceToTargetPose - v_robot * flightTime
        (v_shooter) * flight_time = distanceToVirtualPose

        Looking at the first equation, we can find the virtual pose with the flight time,
        but looking at the second equation, to get the flight time we need to solveBallisticWithSpeed()
        using the virtual pose, so we have a circular dependence.

        Thus, we can make an initial guess for the flight time: the flight time if the robot were stationary
        We want our guess to converge such that the left side equals the right side:
        (v_shooter) * t_guess = distanceToVirtualPose = distance - v_robot * t_guess, which would make t_guess = flightTime

        We do the right side first using our inital guess, and then update t_guess with a new guess by
        calculating the flightTime to that virtualPose.

        The pose is that the flightTime converges within maxIterations.
        */

        InterpolatedShotInfo sol =
                InterpolationCalculator.interpolateShotInfo(turretPose, targetPose);
        InterpolatedShotInfo newSol;

        double t_guess = sol.flightTimeSeconds();

        Pose2d virtualPose = targetPose;

        for (int i = 0; i < maxIterations; i++) {

            Telemetry.log("Superstructure/SOTM/iteration #", i);

            double dx = vTurretX * t_guess;
            double dy = vTurretY * t_guess;

            virtualPose =
                    new Pose2d(
                            targetPose.getX() - dx,
                            targetPose.getY() - dy,
                            targetPose.getRotation());

            newSol = InterpolationCalculator.interpolateShotInfo(turretPose, virtualPose);

            if (Math.abs(newSol.flightTimeSeconds() - t_guess) < timeTolerance) {
                break;
            }

            t_guess = newSol.flightTimeSeconds();

            sol = newSol;
        }

        Translation2d virtualTranslation = virtualPose.getTranslation();
        Translation2d turretTranslation = turretPose.getTranslation();

        double yaw =
                Math.atan2(
                        virtualTranslation.getY() - turretTranslation.getY(),
                        virtualTranslation.getX() - turretTranslation.getX());

        // Rotation2d targetTurretAngle = Robot.isReal() ?
        //     Rotation2d.fromRadians(-yaw).plus(robotPose.getRotation()) :
        //     Rotation2d.fromRadians(yaw).minus(robotPose.getRotation());

        return new MoveSolution(
                sol.targetHoodAngle(),
                TurretAngleCalculator.getPointAtTargetAngle(
                        virtualTranslation, turretTranslation, robotHeading),
                sol.targetRPM(),
                virtualPose,
                sol.flightTimeSeconds());
    }

    public static MoveSolution solveFOTM(
            Pose2d turretPose,
            Pose2d targetPose,
            Rotation2d robotHeading,
            double vTurretX,
            double vTurretY,
            int maxIterations,
            double timeTolerance) {

        InterpolatedFerryInfo sol =
                InterpolationCalculator.interpolateFerryingInfo(turretPose, targetPose);

        double t_guess = sol.flightTimeSeconds();

        Pose2d virtualPose = targetPose;

        for (int i = 0; i < maxIterations; i++) {

            Telemetry.log("Superstructure/FOTM/iteration #", i);

            double dx = vTurretX * t_guess;
            double dy = vTurretY * t_guess;

            virtualPose =
                    new Pose2d(
                            targetPose.getX() - dx,
                            targetPose.getY() - dy,
                            targetPose.getRotation());

            InterpolatedFerryInfo newSol =
                    InterpolationCalculator.interpolateFerryingInfo(turretPose, virtualPose);

            if (Math.abs(newSol.flightTimeSeconds() - t_guess) < timeTolerance) {
                break;
            }

            t_guess = newSol.flightTimeSeconds();

            sol = newSol;
        }

        if (virtualPose.getMeasureY().gte(FieldConstants.WIDTH)) {
            virtualPose =
                    new Pose2d(
                            virtualPose.getX(),
                            FieldConstants.WIDTH.in(Meters),
                            virtualPose.getRotation());
        } else if (virtualPose.getY() <= 0) {
            virtualPose = new Pose2d(virtualPose.getX(), 0, virtualPose.getRotation());
        }

        Translation2d virtualTranslation = virtualPose.getTranslation();
        Translation2d turretTranslation = turretPose.getTranslation();

        return new MoveSolution(
                sol.targetHoodAngle(),
                TurretAngleCalculator.getPointAtTargetAngle(
                        virtualTranslation, turretTranslation, robotHeading),
                sol.targetRPM(),
                virtualPose,
                sol.flightTimeSeconds());
    }

    public static void updateSOTMSolution() {

        Drive drive = Drive.getInstance();

        Pose2d turretPose = drive.getTurretPose();
        Pose2d robotPose = drive.getPose();
        Pose2d hubPose = FieldConstants.HUB_CENTER;

        ChassisVelocities robotRelativeSpeeds = drive.getChassisSpeeds();
        ChassisVelocities fieldRelativeSpeeds =
                robotRelativeSpeeds.toRobotRelative(robotPose.getRotation());

        // Pigeon2 pigeon = drive.getPigeon2();
        // double ax = pigeon.getAccelerationX().getValueAsDouble() * g;
        // double ay = pigeon.getAccelerationY().getValueAsDouble() * g;

        Transform2d robotToTurret = turretPose.minus(robotPose);
        double omega = robotRelativeSpeeds.omega;

        /*
        There is a delay dt between the target turret angle and the actual turret angle. That is, by the time the
        turret reaches its target angle, the robot would already be at a future position and rotation.
        To account for this, we simply use the robot's pose and rotation dt time in the future instead of the current robot pose and rotation
        to calculate the turret angle, shooter rpm, and hood angle.
        That way, when we reach tolerance and fire at the future pose and rotation, the parameters will be correct.
        */

        double t = SOTM.UPDATE_DELAY.getAsDouble();

        Twist2d robotTwist =
                new Twist2d(robotRelativeSpeeds.vx * t, robotRelativeSpeeds.vy * t, omega * t);

        Twist2d accelRobotTwist =
                new Twist2d(robotRelativeSpeeds.vx * t, robotRelativeSpeeds.vy * t, omega * t);

        Transform2d futureRobotTransform = robotTwist.exp();

        Pose2d futureRobotPose =
                new Pose2d(
                        futureRobotTransform.getTranslation(), futureRobotTransform.getRotation());

        if (accountForAccel.get()) {
            futureRobotTransform = accelRobotTwist.exp();
        }

        Pose2d futureTurretPose = futureRobotPose.transformBy(robotToTurret);

        Translation2d r = turretPose.getTranslation().minus(robotPose.getTranslation());
        // not only does the ball exit with the xy velocity of the turret, but also the tangential
        // velocity from the robot's rotation (r * omega)
        double vTurretX = fieldRelativeSpeeds.vx - omega * r.getY();
        double vTurretY = fieldRelativeSpeeds.vy + omega * r.getX();

        // if (accountForAccel.get()) {
        //     Translation2d fieldAccel = new Translation2d(ax, ay)
        //         .rotateBy(robotPose.getRotation());

        //     vTurretX += fieldAccel.getX() * t;
        //     vTurretY += fieldAccel.getY() * t;
        // }

        /*
        this part simply shifts where we're aiming from the hub's center to the corresponding rim of the hub
        based on our field relative robot velocity.
        i.e. if we are moving up torwards the hub, we shift our aim down to the bottom rim of the hub.
        */

        // Vector2D oppositeDirection = new Vector2D(new Translation2d(
        //     -fieldRelativeSpeeds.vx,
        //     -fieldRelativeSpeeds.vy
        // ));

        // if (oppositeDirection.magnitude() < Settings.drive.MODULE_VELOCITY_DEADBAND_M_PER_S) {
        //     oppositeDirection = Vector2D.kOrigin;
        // }
        // else {
        //     oppositeDirection = oppositeDirection.normalize();
        // }

        // hubPose = hubPose.plus(
        //     new Transform2d(
        //         oppositeDirection.x * Field.HUB_RADIUS,
        //         oppositeDirection.y * Field.HUB_RADIUS,
        //         Rotation2d.kZero
        //     )
        // );

        hubSol =
                solveSOTM(
                        futureTurretPose,
                        hubPose,
                        futureRobotPose.getRotation(),
                        vTurretX,
                        vTurretY,
                        SOTM.MAX_ITERATIONS,
                        SOTM.TIME_TOLERANCE);

        hubPose2d.setPose(
                Robot.isBlue() ? hubPose : FieldConstants.transformToOppositeAlliance(hubPose));
        virtualHubPose2d.setPose(
                (Robot.isBlue()
                        ? hubSol.virtualPose()
                        : FieldConstants.transformToOppositeAlliance(hubSol.virtualPose())));
        futureTurretPose2d.setPose(
                (Robot.isBlue()
                        ? futureTurretPose
                        : FieldConstants.transformToOppositeAlliance(futureTurretPose)));

        Telemetry.log(
                "Superstructure/SOTM/calculated turret angle",
                hubSol.targetTurretAngle().magnitude());
        Telemetry.log(
                "Superstructure/SOTM/calculated hood angle", hubSol.targetHoodAngle().magnitude());
        Telemetry.log("Superstructure/SOTM/calculated flight time", hubSol.flightTime());

        Logger.recordOutput("Superstructure/SOTM/virtual pose", virtualHubPose2d.getPose());
        Logger.recordOutput(
                "Superstructure/SOTM/turret dist to virtual pose",
                futureTurretPose
                        .getTranslation()
                        .getDistance(hubSol.virtualPose().getTranslation()));
    }

    public static void updateFOTMSolution() {
        Drive drive = Drive.getInstance();

        Pose2d turretPose = drive.getTurretPose();
        Pose2d robotPose = drive.getPose();
        Pose2d ferryPose = FieldConstants.getFerryZonePose(turretPose.getTranslation());

        ChassisVelocities robotRelativeSpeeds = drive.getChassisSpeeds();
        ChassisVelocities fieldRelativeSpeeds =
                robotRelativeSpeeds.toRobotRelative(robotPose.getRotation());

        double omega = robotRelativeSpeeds.omega;
        double t = SOTM.UPDATE_DELAY.getAsDouble();

        Twist2d robotTwist =
                new Twist2d(robotRelativeSpeeds.vx * t, robotRelativeSpeeds.vy * t, omega * t);

        Transform2d futureRobotTransform = robotTwist.exp();

        Pose2d futureRobotPose =
                new Pose2d(
                        futureRobotTransform.getTranslation(), futureRobotTransform.getRotation());

        Transform2d robotToTurret = turretPose.minus(robotPose);
        Pose2d futureTurretPose = futureRobotPose.transformBy(robotToTurret);

        Translation2d r = turretPose.getTranslation().minus(robotPose.getTranslation());

        double vTurretX = fieldRelativeSpeeds.vx - omega * r.getY();
        double vTurretY = fieldRelativeSpeeds.vy + omega * r.getX();

        ferrySol =
                solveFOTM(
                        futureTurretPose,
                        ferryPose,
                        futureRobotPose.getRotation(),
                        vTurretX,
                        vTurretY,
                        SOTM.MAX_ITERATIONS,
                        SOTM.TIME_TOLERANCE);

        ferryPose2d.setPose(
                Robot.isBlue() ? ferryPose : FieldConstants.transformToOppositeAlliance(ferryPose));
        virtualFerryPose2d.setPose(
                (Robot.isBlue()
                        ? ferrySol.virtualPose()
                        : FieldConstants.transformToOppositeAlliance(ferrySol.virtualPose())));
        futureTurretPose2d.setPose(
                (Robot.isBlue()
                        ? futureTurretPose
                        : FieldConstants.transformToOppositeAlliance(futureTurretPose)));

        Telemetry.log(
                "Superstructure/FOTM/calculated turret angle",
                ferrySol.targetTurretAngle().magnitude());
        Telemetry.log(
                "Superstructure/FOTM/calculated hood angle",
                ferrySol.targetHoodAngle().magnitude());
        Telemetry.log("Superstructure/FOTM/calculated flight time", ferrySol.flightTime());
        Telemetry.log(
                "Superstructure/FOTM/turret dist to ferry pose",
                futureTurretPose
                        .getTranslation()
                        .getDistance(ferrySol.virtualPose().getTranslation()));
    }

    public static Angle calculateHoodAngleSOTM() {
        return hubSol.targetHoodAngle();
    }

    public static Angle calculateTurretAngleSOTM() {
        return hubSol.targetTurretAngle();
    }

    public static AngularVelocity calculateShooterRPMSOTM() {
        return hubSol.targetShooterRPM();
    }

    public static Angle calculateHoodAngleFOTM() {
        // TODO: don't forget to change this back to the solution!!
        // return ferrySol.targetHoodAngle();
        // return Rotation2d.fromDegrees(40);
        return HoodAngles.FERRY_ANGLE;
    }

    public static Angle calculateTurretAngleFOTM() {
        return ferrySol.targetTurretAngle();
    }

    public static AngularVelocity calculateShooterRPMFOTM() {
        return ferrySol.targetShooterRPM();
    }
}
