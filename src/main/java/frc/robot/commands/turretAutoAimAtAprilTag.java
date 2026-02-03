package frc.robot.commands;

import com.revrobotics.spark.SparkBase.ControlType;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.TurretSubsystem;

public class turretAutoAimAtAprilTag extends Command {
    private TurretSubsystem m_turretSubsystem;
    private double setPoint;

    public turretAutoAimAtAprilTag(TurretSubsystem turretSubsystem, double setPoint) {
        this.m_turretSubsystem = turretSubsystem;
        this.setPoint = setPoint;
        addRequirements(m_turretSubsystem);
    }

    @Override
    public void end(boolean interrupted) {

    }

    @Override
    public void execute() {
        if (m_turretSubsystem.getBestTargetTagID() == 10) {
            m_turretSubsystem.getDesiredTurretAngle();
        }
    }

    @Override
    public void initialize() {
        if (m_turretSubsystem.getBestTargetTagID() == 10) {
            m_turretSubsystem.getDesiredTurretAngle();
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
