package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.Climber.ClimberSetpoint;

public class SetClimberTarget extends Command{
    private final Climber m_climber;
    private final ClimberSetpoint m_setTarget;

    public SetClimberTarget(Climber climber, ClimberSetpoint setTarget){
        m_climber = climber;
        m_setTarget = setTarget;
    }

    @Override
    public void initialize() {
        m_climber.setClimberTarget(m_setTarget);
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}