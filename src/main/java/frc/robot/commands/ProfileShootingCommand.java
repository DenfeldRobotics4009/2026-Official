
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

    public ProfileShootingCommand(TurretSubsystem turretSubsystem, DriveTrain driveTrain, Pose2d targetPose) {
        this.m_turretSubsystem = turretSubsystem;
        this.m_driveTrain = driveTrain;
        this.targetPose = targetPose;
        shotProfileMap.put(3.2, 3000.0);
        shotProfileMap.put(5.66, 36250.0);
        shotProfileMap.put(3.4, 3000.0);
        shotProfileMap.put(2.3, 2700.0);
        shotProfileMap.put(4.26, 3275.0);
        shotProfileMap.put(3.01, 2850.0);

        addRequirements(m_turretSubsystem);
    }
    @Override
    public void end(boolean interrupted) {
        m_turretSubsystem.setFlywheelSpeed(0);;
    }


    @Override
    public void execute() {
        double turretAngleTheta = Math.toRadians(DriveTrain.getInstance().getHeading());
        double turretY = (Constants.TurretConstants.turretOffsety * (Math.cos(turretAngleTheta)) + (Constants.TurretConstants.turretOffsetX * (Math.sin(turretAngleTheta))));
        double turretX = (Constants.TurretConstants.turretOffsetX * (Math.cos(turretAngleTheta)) - (Constants.TurretConstants.turretOffsety * (Math.sin(turretAngleTheta))));
        //0.127
        double y1 = targetPose.getY();
        double x1 = targetPose.getX();
        double y2 = DriveTrain.getInstance().getPose().getY() + turretY;
        double x2 = DriveTrain.getInstance().getPose().getX() + turretX;

        double xDisSqr = Math.pow(x2 - x1,2);
        double yDisSqr = Math.pow(y2 - y1,2);
        double DistanceToHub = Math.sqrt(xDisSqr+yDisSqr);
         DistanceToHub = SmartDashboard.getNumber("Distance to Hub", DistanceToHub);
        String table = "ProfileShooting/";
        SmartDashboard.putNumber(table + "X", targetPose.getX());
        SmartDashboard.putNumber(table + "Y", targetPose.getY());
        SmartDashboard.putNumber(table + "TurretPosX", x2);
        SmartDashboard.putNumber(table + "TurretPosY", y2);
        m_turretSubsystem.setFlywheelSpeed(shotProfileMap.get(Math.sqrt(xDisSqr+yDisSqr)));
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