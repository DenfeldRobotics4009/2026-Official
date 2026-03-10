package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.AgitatorSubsystem;

public class SpinKickerCommand extends Command{
    private double kickerSpeed;
    private AgitatorSubsystem m_AgitatorSubsystem;

    public SpinKickerCommand(AgitatorSubsystem agitatorSubsystem, double kickerSpeed){
        this.kickerSpeed = kickerSpeed;
        this.m_AgitatorSubsystem = agitatorSubsystem;
    }

    @Override
    public void end(boolean interrupted) {
        m_AgitatorSubsystem.setKickerSpeed(0);
    }

    @Override
    public void execute(){
        m_AgitatorSubsystem.setKickerSpeed(kickerSpeed);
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

