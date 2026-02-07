package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.HopperSubsystem.HopperSetpoint;
import frc.robot.subsystems.HopperSubsystem;

public class ManualHopperTargetCommand extends Command{
    private HopperSubsystem m_hopperSubsystem;
    private double speed;

    public ManualHopperTargetCommand(HopperSubsystem hopperSubsystem, double speed) {
        this.m_hopperSubsystem = hopperSubsystem;
        this.speed = speed;

        addRequirements(m_hopperSubsystem);
    }

    @Override
    public void execute () {
        HopperSubsystem.getInstance().setHopperManualSpeed(speed);
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        HopperSubsystem.getInstance().setHopperManualSpeed(0);
    }
    
}
