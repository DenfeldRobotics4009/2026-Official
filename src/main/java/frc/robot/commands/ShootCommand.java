
package frc.robot.commands;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.DriveTrain;
import frc.robot.subsystems.TurretSubsystem;

public class ShootCommand extends Command {
    private TurretSubsystem m_turretSubsystem;
    private InterpolatingDoubleTreeMap shotProfileMap = new InterpolatingDoubleTreeMap();
    


    // private double speed;
    private double flywheelTargetSpeed;
    public ShootCommand(TurretSubsystem turretSubsystem, double flywheelTargetSpeed) {
        this.m_turretSubsystem = turretSubsystem;
        this.flywheelTargetSpeed = flywheelTargetSpeed;
        shotProfileMap.put(3.2, 3000.0);

        addRequirements(m_turretSubsystem);
    }
    @Override
    public void end(boolean interrupted) {

    }
    @Override
    public void execute() {
        double tY = targetPose.getY();
        double tX = targetPose.getX();
        double rY = DriveTrain.getInstance().getPose().getY();
        double rX = DriveTrain.getInstance().getPose().getX();
        m_turretSubsystem.setFlywheelSpeed(shotProfileMap.get(null));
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