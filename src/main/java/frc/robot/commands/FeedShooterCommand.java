package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.AgitatorSubsystem;

public class FeedShooterCommand extends Command{
    private AgitatorSubsystem m_agitatorSubsystem;
    private double feederSpeed;
    private double agitatorSpeed;
        public FeedShooterCommand(AgitatorSubsystem agitatorSubsystem, double feederSpeed, double agitatorSpeed) {
        this.m_agitatorSubsystem = agitatorSubsystem;
        this.feederSpeed = feederSpeed;
        this.agitatorSpeed = agitatorSpeed;
    }

        @Override
    public void end(boolean interrupted) {
        m_agitatorSubsystem.setFeederSpeed(0);
        m_agitatorSubsystem.setAgitatorSpeed(0);
    }
    @Override
    public void execute() {
        m_agitatorSubsystem.setFeederSpeed(feederSpeed);
        m_agitatorSubsystem.setAgitatorSpeed(agitatorSpeed);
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
