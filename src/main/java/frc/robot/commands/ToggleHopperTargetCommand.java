package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.HopperSubsystem.HopperSetpoint;
import frc.robot.subsystems.HopperSubsystem;

public class ToggleHopperTargetCommand extends Command{
    private boolean hopperIn = true;
    private boolean isDone = false;

    public ToggleHopperTargetCommand(){
    }

    @Override
    public void execute () {
        // If the hopper is currently in, set hopper target to out.
        if (hopperIn) {
            hopperIn = false;
            HopperSubsystem.getInstance().setHopperTarget(HopperSetpoint.OUT);
        // If the hopper is currently out, set hopper target to in.
        } else {
            hopperIn = true;
            HopperSubsystem.getInstance().setHopperTarget(HopperSetpoint.IN);
        }
        isDone = true;
    }

    @Override
    public boolean isFinished() {
        return isDone;
    }
    
}
