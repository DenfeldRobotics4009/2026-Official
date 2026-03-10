// package frc.robot.commands;

// import edu.wpi.first.wpilibj2.command.Command;
// import frc.robot.subsystems.ClimberSubsystem;
// import frc.robot.subsystems.ClimberSubsystem.ClimberSetpoint;

// public class ToggleClimberTargetCommand extends Command{

//     public ToggleClimberTargetCommand(){
//     }

//     @Override
//     public void execute () {
//         // If the intake is currently down, set intake target to up.
//         if (ClimberSubsystem.getInstance().climberTarget == ClimberSetpoint.DOWN) {
//             ClimberSubsystem.getInstance().setClimberTarget(ClimberSetpoint.UP);
//         // If the intake is currently up, set intake target to down.
//         } else {

//             ClimberSubsystem.getInstance().setClimberTarget(ClimberSetpoint.DOWN);
//         }

//     }

//     @Override
//     public boolean isFinished() {
//      return true;   
//     }
    
// }
