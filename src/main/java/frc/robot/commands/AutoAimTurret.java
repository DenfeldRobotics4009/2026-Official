package frc.robot.commands;


import frc.robot.subsystems.TurretSubsystem;

import com.revrobotics.spark.SparkBase.ControlType;

import edu.wpi.first.wpilibj2.command.Command;

public class AutoAimTurret extends Command {
    private TurretSubsystem m_turretSubsystem;

    public AutoAimTurret(TurretSubsystem turretSubsystem) {
        this.m_turretSubsystem = turretSubsystem;
        addRequirements(m_turretSubsystem);
    }

    @Override
    public void end(boolean interrupted) {
        m_turretSubsystem.setTurretSpeed(0);
    }

    @Override
    public void execute() {
        // Only set target angle if the apriltag target is on the hub
        if (m_turretSubsystem.getBestTargetTagID() == 10) {
            // TODO: change to be actual values for 180 degrees
            if (m_turretSubsystem.getTurretEncoderValue() > 180 || m_turretSubsystem.getTurretEncoderValue() < 180) {
                m_turretSubsystem.turretMotorClosedLoopController.setSetpoint(m_turretSubsystem.getDesiredTurretAngle(), ControlType.kPosition);
            }
        }
    }

    @Override
    public void initialize() {
        super.initialize();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
