package frc.robot.commands;

import frc.robot.subsystems.AgitatorSubsystem;
import frc.robot.subsystems.TurretSubsystem;
import edu.wpi.first.wpilibj2.command.Command;

public class SimProfileShootingTableCommand extends Command {
    private TurretSubsystem m_turretSubsystem;
    private double kickerSpeed;

    public SimProfileShootingTableCommand(TurretSubsystem turretSubsystem, double kickerSpeed) {
        this.m_turretSubsystem = turretSubsystem;
        this.kickerSpeed = kickerSpeed;
    }

    @Override
    public void end(boolean interrupted) {
        m_turretSubsystem.setFlywheelSpeed(0);
        AgitatorSubsystem.getInstance().setKickerSpeed(0);
        }

    @Override
    public void execute() {
        m_turretSubsystem.calculateShotProfile();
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
