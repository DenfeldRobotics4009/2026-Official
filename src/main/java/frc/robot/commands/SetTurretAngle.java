package frc.robot.commands;


import frc.robot.subsystems.TurretSubsystem;

import com.revrobotics.spark.SparkBase.ControlType;

import edu.wpi.first.wpilibj2.command.Command;

public class SetTurretAngle extends Command {
    private TurretSubsystem m_turretSubsystem;
    private double setpoint;

    public SetTurretAngle(TurretSubsystem turretSubsystem, double setpoint) {
        this.m_turretSubsystem = turretSubsystem;
        this.setpoint = setpoint;
        addRequirements(m_turretSubsystem);
    }

    @Override
    public void end(boolean interrupted) {

    }

    @Override
    public void execute() {
            m_turretSubsystem.setTurretFieldRelativeSetpoint(setpoint);
    }

    @Override
    public void initialize() {
        m_turretSubsystem.setTurretFieldRelativeSetpoint(setpoint);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
