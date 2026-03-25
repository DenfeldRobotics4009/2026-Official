package frc.robot.commands;

import frc.robot.Configs.Agitator;
import frc.robot.subsystems.AgitatorSubsystem;
import frc.robot.subsystems.TurretSubsystem;
import edu.wpi.first.wpilibj2.command.Command;

public class AimTurretCommand extends Command {
    private TurretSubsystem m_turretSubsystem;
    private double kickerSpeed;

    public AimTurretCommand(TurretSubsystem turretSubsystem, double kickerSpeed) {
        this.m_turretSubsystem = turretSubsystem;
        this.kickerSpeed = kickerSpeed;
    }

    @Override
    public void end(boolean interrupted) {
        TurretSubsystem.getInstance().stopTurretMotorFromSpinning();
        m_turretSubsystem.setFlywheelSpeed(0);
        AgitatorSubsystem.getInstance().setKickerSpeed(0);
    }

    @Override
    public void execute() {
        m_turretSubsystem.calculateShotProfile();
        m_turretSubsystem.calculateTurretMotion();
        AgitatorSubsystem.getInstance().setKickerSpeed(kickerSpeed);
    }

    @Override
    public void initialize() {
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
