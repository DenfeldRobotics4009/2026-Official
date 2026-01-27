// package frc.robot.commands;


// import frc.robot.subsystems.TurretSubsystem;
// import edu.wpi.first.wpilibj2.command.Command;

// public class AutoAimTurret extends Command {
//     private TurretSubsystem m_turretSubsystem;

//     public AutoAimTurret(TurretSubsystem turretSubsystem) {
//         this.m_turretSubsystem = turretSubsystem;
//     //    this.speed = speed;
//         addRequirements(m_turretSubsystem);
//     }

//     @Override
//     public void end(boolean interrupted) {
//         m_turretSubsystem.setTurretSpeed(0);
//     }

//     @Override
//     public void execute() {
//         m_turretSubsystem.setDesiredTurretAngle();
//     }

//     @Override
//     public void initialize() {
//         super.initialize();
//     }

//     @Override
//     public boolean isFinished() {
//         return false;
//     }
// }
