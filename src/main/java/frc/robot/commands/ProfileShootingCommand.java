
package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.DriveTrain;
import frc.robot.subsystems.TurretSubsystem;

public class ProfileShootingCommand extends Command {
    private TurretSubsystem m_turretSubsystem;
    private InterpolatingDoubleTreeMap shotProfileMap = new InterpolatingDoubleTreeMap();
    private DriveTrain m_driveTrain;
    private Pose2d targetPose;
    private double modifier;

    public ProfileShootingCommand(TurretSubsystem turretSubsystem, DriveTrain driveTrain, Pose2d targetPose, double modifier) {
        this.m_turretSubsystem = turretSubsystem;
        this.m_driveTrain = driveTrain;
        this.targetPose = targetPose;
        this.modifier = modifier;
        shotProfileMap.put(2.3, 2700.0);
        shotProfileMap.put(3.01, 2850.0);
        shotProfileMap.put(3.2, 3000.0);
        shotProfileMap.put(3.4, 3050.0);
        shotProfileMap.put(4.26, 3275.0);
        shotProfileMap.put(5.66, 3625.0);

    }
    @Override
    public void end(boolean interrupted) {
        m_turretSubsystem.setFlywheelSpeed(0);
    }


    @Override
    public void execute() {
        double rTheta = DriveTrain.getInstance().getPose().getRotation().getRadians();
         double turretXOffset = ((Constants.DriveConstants.kWheelBase / 2) - Constants.TurretConstants.turretOffsetX);
        double turretYOffset = ((Constants.DriveConstants.kTrackWidth / -2) - Constants.TurretConstants.turretOffsety);
        double y2 = DriveTrain.getInstance().getPose().getY() + (turretYOffset * Math.cos(Math.toRadians(rTheta))) + turretXOffset * Math.sin(Math.toRadians(rTheta));
        double x2 = DriveTrain.getInstance().getPose().getX() + (turretXOffset * Math.cos(Math.toRadians(rTheta))) - turretYOffset * Math.sin(Math.toRadians(rTheta));

        double y1 = targetPose.getY();
        double x1 = targetPose.getX();

        double xDisSqr = Math.pow(x2 - x1,2);
        double yDisSqr = Math.pow(y2 - y1,2);
        double DistanceToHub = Math.sqrt(xDisSqr+yDisSqr);
        SmartDashboard.putNumber("Distance to Hub", DistanceToHub);
        String table = "ProfileShooting/";
        SmartDashboard.putNumber(table + "X", targetPose.getX());
        SmartDashboard.putNumber(table + "Y", targetPose.getY());
        SmartDashboard.putNumber(table + "TurretPosX", x2);
        SmartDashboard.putNumber(table + "TurretPosY", y2);
        m_turretSubsystem.setFlywheelSpeed((shotProfileMap.get(Math.sqrt(xDisSqr+yDisSqr))) * modifier);
        SmartDashboard.putNumber( table + "final flywheel speed", (shotProfileMap.get(Math.sqrt(xDisSqr+yDisSqr))) * modifier);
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