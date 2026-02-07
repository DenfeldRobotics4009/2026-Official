package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.HopperSubsystem.HopperSetpoint;
import frc.robot.subsystems.HopperSubsystem;

public class ToggleHopperTargetCommand extends Command{


    public ToggleHopperTargetCommand(){
    }

    @Override
    public void execute () {
        // If the hopper is currently in, set hopper target to out.
        if (HopperSubsystem.getInstance().hopperTarget == HopperSetpoint.IN) {
            
            HopperSubsystem.getInstance().setHopperTarget(HopperSetpoint.OUT);
        // If the hopper is currently out, set hopper target to in.
        } else {
            HopperSubsystem.getInstance().setHopperTarget(HopperSetpoint.IN);
        }
    }

    @Override
    public boolean isFinished() {
        return true;
    }
    
}
