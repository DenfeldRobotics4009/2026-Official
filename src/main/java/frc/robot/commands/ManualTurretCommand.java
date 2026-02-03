package frc.robot.commands;


import frc.robot.subsystems.DriveTrain;
import frc.robot.subsystems.TurretSubsystem;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;

public class ManualTurretCommand extends Command {
    private TurretSubsystem m_turretSubsystem;
    private double speed;


    public ManualTurretCommand(TurretSubsystem turretSubsystem, double speed) {
        this.m_turretSubsystem = turretSubsystem;
        this.speed = speed;
        
        addRequirements(m_turretSubsystem);
    }

    @Override
    public void end(boolean interrupted) {
        m_turretSubsystem.setTurretSpeed(0);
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
