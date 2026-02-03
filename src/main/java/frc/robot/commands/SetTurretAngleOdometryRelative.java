package frc.robot.commands;


import frc.robot.subsystems.TurretSubsystem;
import frc.robot.subsystems.DriveTrain;
import frc.robot.Constants;

import com.revrobotics.spark.SparkBase.ControlType;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;

public class SetTurretAngleOdometryRelative extends Command {
    private TurretSubsystem m_turretSubsystem;
    private Pose2d targetPose;

    public SetTurretAngleOdometryRelative(TurretSubsystem turretSubsystem, Pose2d targetPose) {
        this.m_turretSubsystem = turretSubsystem;
        this.targetPose = targetPose;
        addRequirements(m_turretSubsystem);
    }

    @Override
    public void end(boolean interrupted) {

    }

    @Override
    public void execute() {
        Pose2d currentRobotPose2d = DriveTrain.getInstance().getPose();

        // Calculate desired angle by subtracting robot theta from target theta.
        double tY = targetPose.getY();
        double tX = targetPose.getX();
        double rY = currentRobotPose2d.getY();
        double rX = currentRobotPose2d.getX();

        double tTheta = Math.toDegrees(Math.tan((tY - rY) / (tX - rX)));
        double rTheta = Math.toDegrees(DriveTrain.getInstance().getHeading());
        double desiredTheta = tTheta - rTheta;

        m_turretSubsystem.setTurretOdometryRelativeSetpoint(desiredTheta);
        
    }

    @Override
    public void initialize() {
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
