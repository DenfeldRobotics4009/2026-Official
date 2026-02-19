
package frc.robot.commands;

import com.revrobotics.spark.SparkBase.ControlType;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.TurretSubsystem;

public class ShootCommand extends Command {
    private TurretSubsystem m_turretSubsystem;
    private double speed;
    private double flywheelTargetSpeed;
    public ShootCommand(TurretSubsystem turretSubsystem, double flywheelTargetSpeed) {
        this.m_turretSubsystem = turretSubsystem;
        this.flywheelTargetSpeed = flywheelTargetSpeed;
        addRequirements(m_turretSubsystem);
    }
    @Override
    public void end(boolean interrupted) {
        // m_turretSubsystem.setFlywheelSpeed(0);
        m_turretSubsystem.flywheelClosedLoopController.setSetpoint(flywheelTargetSpeed, ControlType.kVelocity);
    }
    @Override
    public void execute() {
        m_turretSubsystem.flywheelClosedLoopController.setSetpoint(flywheelTargetSpeed, ControlType.kVelocity);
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