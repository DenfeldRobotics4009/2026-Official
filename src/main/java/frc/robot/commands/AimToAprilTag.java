package frc.robot.commands;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.TurretSubsystem;

public class AimToAprilTag extends Command {
    private TurretSubsystem m_turretSubsystem;

    public AimToAprilTag(TurretSubsystem turretSubsystem) {
        this.m_turretSubsystem = turretSubsystem;
        
        addRequirements(m_turretSubsystem);
    }

    @Override
    public void end(boolean interrupted) {

    }

    @Override
    public void execute() {
        TurretSubsystem.getInstance().aimToTag(0);
    }

        @Override
    public void initialize() {
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
