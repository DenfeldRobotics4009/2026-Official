package frc.robot.commands;


import frc.robot.subsystems.TurretSubsystem;
import frc.robot.Constants;
import frc.robot.Configs.Turret;
import frc.robot.subsystems.DriveTrain;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

public class AimTurretCommand extends Command {
    private TurretSubsystem m_turretSubsystem;

    public AimTurretCommand(TurretSubsystem turretSubsystem) {
        this.m_turretSubsystem = turretSubsystem;
        addRequirements(m_turretSubsystem);
    }

    @Override
    public void end(boolean interrupted) {
        TurretSubsystem.getInstance().stopTurretMotorFromSpinning();
        m_turretSubsystem.setFlywheelSpeed(0);
    }

    @Override
    public void execute() {
        m_turretSubsystem.calculateShotProfile();
        m_turretSubsystem.calculateTurretMotion();
    }

    @Override
    public void initialize() {
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
