
package frc.robot.commands;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.TurretSubsystem;

public class turretCommand extends Command {
    private TurretSubsystem m_turretSubsystem;
    private double speed;
    public turretCommand(TurretSubsystem turretSubsystem, double speed) {
        this.m_turretSubsystem = turretSubsystem;
        this.speed = speed;
        addRequirements(m_turretSubsystem);
    }
    @Override
    public void end(boolean interrupted) {
        m_turretSubsystem.setTurretSpeed(0.75);
    }
    @Override
    public void execute() {
        m_turretSubsystem.setTurretSpeed(speed);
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