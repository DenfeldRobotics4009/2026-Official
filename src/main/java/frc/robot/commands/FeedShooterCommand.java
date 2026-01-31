package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.AgitatorSubsystem;

public class FeedShooterCommand extends Command{
    private AgitatorSubsystem m_agitatorSubsystem;
    private double speed;
        public FeedShooterCommand(AgitatorSubsystem agitatorSubsystem, double speed) {
        this.m_agitatorSubsystem = agitatorSubsystem;
    }

        @Override
    public void end(boolean interrupted) {
        m_agitatorSubsystem.setFeederSpeed(0);
        m_agitatorSubsystem.setAgitatorSpeed(0);
    }
    @Override
    public void execute() {
        m_agitatorSubsystem.setFeederSpeed(speed);
        m_agitatorSubsystem.setAgitatorSpeed(speed);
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
