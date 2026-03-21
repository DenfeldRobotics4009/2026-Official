package frc.robot.commands;

import frc.robot.subsystems.TurretSubsystem;
import edu.wpi.first.wpilibj2.command.Command;

public class SetTurretForAutoCommand extends Command {
    private TurretSubsystem m_turretSubsystem;
    private double turretSetpoint;
    private double flywheelSetpoint;

    public SetTurretForAutoCommand(TurretSubsystem turretSubsystem, double turretSetpoint, double flywheelSetpoint) {
        this.m_turretSubsystem = turretSubsystem;
        this.turretSetpoint = turretSetpoint;
        this.flywheelSetpoint = flywheelSetpoint;
    }

    @Override
    public void end(boolean interrupted) {
        TurretSubsystem.getInstance().stopTurretMotorFromSpinning();
        m_turretSubsystem.setFlywheelSpeed(0);
    }

    @Override
    public void execute() {
        m_turretSubsystem.setFlywheelSpeed(flywheelSetpoint);
        m_turretSubsystem.setRobotRelativeSetpoint(turretSetpoint);
        m_turretSubsystem.calculateTurretMotion();
    }

    @Override
    public void initialize() {
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
