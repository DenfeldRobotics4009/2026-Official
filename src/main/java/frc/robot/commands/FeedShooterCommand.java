package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.AgitatorSubsystem;

public class FeedShooterCommand extends Command{
    private AgitatorSubsystem m_agitatorSubsystem;
    private double feederSpeed;
    private double agitatorSpeed;
    private double kickerSpeed;
        public FeedShooterCommand(AgitatorSubsystem agitatorSubsystem, double feederSpeed, double agitatorSpeed /*, double kickerSpeed*/) {
        this.m_agitatorSubsystem = agitatorSubsystem;
        this.feederSpeed = feederSpeed;
        this.agitatorSpeed = agitatorSpeed;
        // this.kickerSpeed = kickerSpeed;
    }

    @Override
    public void end(boolean interrupted) {
        m_agitatorSubsystem.setFeederSpeed(0);
        m_agitatorSubsystem.setAgitatorSpeed(0);
        // m_agitatorSubsystem.setKickerSpeed(0);
    }
    @Override
    public void execute() {
        m_agitatorSubsystem.setFeederSpeed(feederSpeed);
        m_agitatorSubsystem.setAgitatorSpeed(agitatorSpeed);
        // m_agitatorSubsystem.setKickerSpeed(kickerSpeed);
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
