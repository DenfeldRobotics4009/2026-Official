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

public class SetTurretAngleOdometryRelative extends Command {
    private TurretSubsystem m_turretSubsystem;
    private DriveTrain m_driveTrain;
    private Pose2d targetPose;

    public SetTurretAngleOdometryRelative(TurretSubsystem turretSubsystem, DriveTrain driveTrain, Pose2d targetPose) {
        this.m_turretSubsystem = turretSubsystem;
        this.m_driveTrain = driveTrain;
        this.targetPose = targetPose;
        addRequirements(m_turretSubsystem);
    }

    @Override
    public void end(boolean interrupted) {
        TurretSubsystem.getInstance().stopTurretMotorFromSpinning();
    }

    @Override
    public void execute() {
        Pose2d currentRobotPose2d = DriveTrain.getInstance().getPose();
        ChassisSpeeds currentRobotSpeeds = DriveTrain.getInstance().getRobotRelativeSpeeds();

        double robotXSpeed = currentRobotSpeeds.vxMetersPerSecond;
        double robotYSpeed = currentRobotSpeeds.vyMetersPerSecond;
        double robotAnglularVelocity = currentRobotSpeeds.omegaRadiansPerSecond;
        double shotTimeSecondsConst = Constants.TurretConstants.shotTimeSeconds;
        Transform2d offsetPose2d = new Transform2d(robotXSpeed*shotTimeSecondsConst, robotYSpeed*shotTimeSecondsConst, new Rotation2d());
        Pose2d leadPos = targetPose.plus(offsetPose2d);



        // Calculate desired angle by subtracting robot theta from target theta.
        double rTheta = currentRobotPose2d.getRotation().getDegrees();

        double turretXOffset = ((Constants.DriveConstants.kWheelBase / 2) - Constants.TurretConstants.turretOffsetX);
        double turretYOffset = ((Constants.DriveConstants.kTrackWidth / -2) - Constants.TurretConstants.turretOffsety);
        double tY = targetPose.getY();
        double tX = targetPose.getX();
        double rY = DriveTrain.getInstance().getPose().getY() + (turretYOffset * Math.cos(Math.toRadians(rTheta))) + turretXOffset * Math.sin(Math.toRadians(rTheta));
        double rX = DriveTrain.getInstance().getPose().getX() + (turretXOffset * Math.cos(Math.toRadians(rTheta))) - turretYOffset * Math.sin(Math.toRadians(rTheta));

        System.out.println("Offset X: " + turretXOffset + " Offset Y: " + turretYOffset);

        double tTheta = Math.toDegrees(Math.atan((tY - rY) / (tX - rX)));
       
        double desiredTheta;

        if (rTheta >= 0) {
            desiredTheta = tTheta - rTheta;
        } else {
            desiredTheta = tTheta - rTheta;
        }

        // desired angle flips 180 degrees if robot x is greater than target x
        if (rX > tX) {
            desiredTheta -= 180;
        }
        TurretSubsystem.getInstance().setRobotRelativeSetpoint(desiredTheta);
        TurretSubsystem.getInstance().calculateTurretMotion();
        System.out.println(desiredTheta);
    }

    @Override
    public void initialize() {
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
