
package frc.robot.commands;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.DriveTrain;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.TurretSubsystem;
import frc.robot.subsystems.IntakeSubsystem.IntakeAngle;

public class ShootCommand extends Command {
    private TurretSubsystem m_turretSubsystem;
    // private double speed;
    private double flywheelTargetSpeed;

    public ShootCommand(TurretSubsystem turretSubsystem, double flywheelTargetSpeed) {
        this.m_turretSubsystem = turretSubsystem;
        this.flywheelTargetSpeed = flywheelTargetSpeed;
    }

    @Override
    public void end(boolean interrupted) {
    TurretSubsystem.getInstance().setFlywheelSpeed(0);
    }
    @Override
    public void execute() {
        double flywheelEditableSpeed = SmartDashboard.getNumber("flywheelTargetSpeed", flywheelTargetSpeed);
        m_turretSubsystem.setFlywheelSpeed(flywheelEditableSpeed);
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