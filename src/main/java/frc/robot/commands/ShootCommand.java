
package frc.robot.commands;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.DriveTrain;
import frc.robot.subsystems.TurretSubsystem;

public class ShootCommand extends Command {
    private TurretSubsystem m_turretSubsystem;
    // private double speed;
    private double flywheelTargetSpeed;

    public ShootCommand(TurretSubsystem turretSubsystem, double flywheelTargetSpeed) {
        this.m_turretSubsystem = turretSubsystem;
        this.flywheelTargetSpeed = flywheelTargetSpeed;
        addRequirements(m_turretSubsystem);
    }
    @Override
    public void end(boolean interrupted) {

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