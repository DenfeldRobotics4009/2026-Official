
package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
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
        // m_turretSubsystem.setHoodSetpoint(0);
    }


    @Override
    public void execute() {
        
        double turretXOffset = ((Constants.DriveConstants.kWheelBase / 2) - Constants.TurretConstants.turretOffsetX);
        double turretYOffset = ((Constants.DriveConstants.kTrackWidth / -2) - Constants.TurretConstants.turretOffsety);
        double rTheta = DriveTrain.getInstance().getPose().getRotation().getRadians();
        double robotX = DriveTrain.getInstance().getPose().getX() + (turretXOffset * Math.cos(Math.toRadians(rTheta))) - turretYOffset * Math.sin(Math.toRadians(rTheta));
        double robotY = DriveTrain.getInstance().getPose().getY() + (turretYOffset * Math.cos(Math.toRadians(rTheta))) + turretXOffset * Math.sin(Math.toRadians(rTheta));

        ChassisSpeeds currentRobotSpeeds = DriveTrain.getInstance().getRobotRelativeSpeeds();
        double robotXSpeed = currentRobotSpeeds.vxMetersPerSecond * Math.cos(Math.toRadians(rTheta)) - turretYOffset * Math.sin(Math.toRadians(rTheta));
        double robotYSpeed = currentRobotSpeeds.vyMetersPerSecond * Math.cos(Math.toRadians(rTheta)) + turretXOffset * Math.sin(Math.toRadians(rTheta));

        double shotFriction = SmartDashboard.getNumber("Shot Friction", 0);
        double targetX = targetPose.getX() - (robotXSpeed * shotFriction);
        double targetY = targetPose.getY() - (robotYSpeed * shotFriction);

        double xDisSqr = Math.pow(robotX - targetX,2);
        double yDisSqr = Math.pow(robotY - targetY,2);
        double DistanceToHub = Math.sqrt(xDisSqr+yDisSqr);

        boolean canHitHub = true;

        SmartDashboard.putNumber("Distance to Hub", DistanceToHub);
        String table = "ProfileShooting/";
        SmartDashboard.putNumber(table + "X", targetPose.getX());
        SmartDashboard.putNumber(table + "Y", targetPose.getY());
        SmartDashboard.putNumber(table + "TurretPosX", robotX);
        SmartDashboard.putNumber(table + "TurretPosY", robotY);
        SmartDashboard.putBoolean("Can reach hub", canHitHub);

        m_turretSubsystem.setFlywheelSpeed((shotProfileMap.get(Math.sqrt(xDisSqr+yDisSqr))) * modifier);
        SmartDashboard.putNumber( table + "final flywheel speed", (shotProfileMap.get(Math.sqrt(xDisSqr+yDisSqr))) * modifier);

        double gxsqr = Constants.TurretConstants.gravity * Math.pow(DistanceToHub, 2);
        double yvsqr = 2 * Constants.TurretConstants.yPos * Math.pow(DistanceToHub, 2);
        double insidesqrt = Math.sqrt(Math.pow(DistanceToHub, 4) - Constants.TurretConstants.gravity*(gxsqr+yvsqr));
        double finalHoodAngle = Constants.TurretConstants.minHoodAngleDegrees;

        if (Double.isNaN(insidesqrt)) {
            canHitHub = false;
            finalHoodAngle = Constants.TurretConstants.minHoodAngleDegrees;
        } else {
            double topOfFraction = Math.pow(DistanceToHub, 2) + insidesqrt;
            double bottomOfFraction = Constants.TurretConstants.gravity * DistanceToHub;
            double insideArcTan = topOfFraction / bottomOfFraction;
            // math is hard
            finalHoodAngle = Math.toDegrees(Math.atan(insideArcTan));
            // m_turretSubsystem.setHoodSetpoint(finalHoodAngle);
        }
    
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