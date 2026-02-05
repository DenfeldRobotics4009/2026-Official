package frc.robot.commands;


import frc.robot.subsystems.TurretSubsystem;
import frc.robot.subsystems.DriveTrain;
import frc.robot.Constants;

import com.revrobotics.spark.SparkBase.ControlType;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj2.command.Command;

public class SetTurretAngleTurretRelative extends Command {
    private TurretSubsystem m_turretSubsystem;

    public SetTurretAngleTurretRelative(TurretSubsystem turretSubsystem) {
        this.m_turretSubsystem = turretSubsystem;
        
        addRequirements(m_turretSubsystem);
    }

    @Override
    public void end(boolean interrupted) {

    }

    @Override
    public void execute() {
        // Calculate desired angle by subtracting transform theta from target theta.
        Transform2d camToTag = m_turretSubsystem.getTurretToTargetTransform3d();
        double tY = camToTag.getY();
        double tX = camToTag.getX();

        double tTheta = Math.toDegrees(Math.atan(tY / tX));
        double currentTheta = m_turretSubsystem.getTurretEncoderValue();

        double desiredTheta = currentTheta + tTheta;

        m_turretSubsystem.setTurretTurretRelativeSetpoint(desiredTheta);
        
    }

    @Override
    public void initialize() {
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
