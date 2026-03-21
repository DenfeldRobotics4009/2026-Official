package frc.robot.commands;

import frc.robot.subsystems.TurretSubsystem;
import edu.wpi.first.wpilibj2.command.Command;

public class AimTurretCommand extends Command {
    private TurretSubsystem m_turretSubsystem;

    public AimTurretCommand(TurretSubsystem turretSubsystem) {
        this.m_turretSubsystem = turretSubsystem;
    }

    @Override
    public void end(boolean interrupted) {
        TurretSubsystem.getInstance().stopTurretMotorFromSpinning();
        m_turretSubsystem.setFlywheelSpeed(0);
    }

    @Override
    public void execute() {
        m_turretSubsystem.calculateShotProfile();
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
