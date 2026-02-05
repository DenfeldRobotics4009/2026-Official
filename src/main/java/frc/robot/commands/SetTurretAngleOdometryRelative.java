package frc.robot.commands;


import frc.robot.subsystems.TurretSubsystem;
import frc.robot.subsystems.DriveTrain;
import frc.robot.Constants;

import com.revrobotics.spark.SparkBase.ControlType;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;

public class SetTurretAngleOdometryRelative extends Command {
    private TurretSubsystem m_turretSubsystem;
    private DriveTrain m_driveTrain;
    private Pose2d targetPose;

    public SetTurretAngleOdometryRelative(TurretSubsystem turretSubsystem, DriveTrain driveTrain, Pose2d targetPose) {
        this.m_turretSubsystem = turretSubsystem;
        this.m_driveTrain = driveTrain;
        this.targetPose = targetPose;
        addRequirements(m_turretSubsystem);
    }

    @Override
    public void end(boolean interrupted) {

    }

    @Override
    public void execute() {
        Pose2d currentRobotPose2d = m_driveTrain.getPose();

        // Calculate desired angle by subtracting robot theta from target theta.
        double tY = targetPose.getY();
        double tX = targetPose.getX();
        double rY = currentRobotPose2d.getY();
        double rX = currentRobotPose2d.getX();

        double tTheta = Math.toDegrees(Math.atan((tY - rY) / (tX - rX)));
        double rTheta = currentRobotPose2d.getRotation().getDegrees();
        double desiredTheta = tTheta - rTheta;

        m_turretSubsystem.setTurretOdometryRelativeSetpoint(-desiredTheta);
        
    }

    @Override
    public void initialize() {
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
