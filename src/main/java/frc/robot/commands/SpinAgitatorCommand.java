package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.AgitatorSubsystem;

public class SpinAgitatorCommand extends Command {
    private AgitatorSubsystem m_agitatorSubsystem;
    private double agitatorSpeed;
    

    public SpinAgitatorCommand(AgitatorSubsystem agitatorSubsystem, double agitatorSpeed){
        this.m_agitatorSubsystem = agitatorSubsystem;
        this.agitatorSpeed = agitatorSpeed;
    }


    @Override
    public void end(boolean interrupted) {
        m_agitatorSubsystem.setAgitatorSpeed(0);
    }

    @Override
    public void execute() {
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
