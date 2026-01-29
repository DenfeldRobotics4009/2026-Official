package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Hopper;
import frc.robot.subsystems.Hopper.HopperSetpoint;

public class SetHopperTarget extends Command{
    private final Hopper m_hopper;
    private final HopperSetpoint m_setTarget;

    public SetHopperTarget(Hopper hopper, HopperSetpoint setTarget){
        m_hopper = hopper;
        m_setTarget = setTarget;
    }

    @Override
    public void initialize() {
        m_hopper.setHopperTarget(m_setTarget);
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}