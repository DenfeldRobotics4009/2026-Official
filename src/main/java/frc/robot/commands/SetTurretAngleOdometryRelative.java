package frc.robot.commands;


import frc.robot.subsystems.TurretSubsystem;
import frc.robot.Constants;
import frc.robot.FieldConstants;
import frc.robot.RobotContainer;
import frc.robot.Configs.Turret;
import frc.robot.subsystems.DriveTrain;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

public class SetTurretAngleOdometryRelative extends Command {
    private TurretSubsystem m_turretSubsystem;
    private DriveTrain m_driveTrain;

    public SetTurretAngleOdometryRelative(TurretSubsystem turretSubsystem, DriveTrain driveTrain) {
        this.m_turretSubsystem = turretSubsystem;
        this.m_driveTrain = driveTrain;
    }

    @Override
    public void end(boolean interrupted) {
        TurretSubsystem.getInstance().stopTurretMotorFromSpinning();
        SmartDashboard.putNumber("Turret Power", 0);
    }

    public static Pose2d getShuttlePose() {
        if (RobotContainer.getCurrentAlliance() == Alliance.Blue) {
            if (DriveTrain.getInstance().getPose().getY() <= FieldConstants.LinesHorizontal.center) {
                return Constants.TurretConstants.shuttlePoseBlueLeft;
            }
            return Constants.TurretConstants.shuttlePoseBlueRight;
        }

        if (DriveTrain.getInstance().getPose().getY() <= FieldConstants.LinesHorizontal.center) {
            return Constants.TurretConstants.shuttlePoseRedLeft;
        } 
        return Constants.TurretConstants.shuttlePoseRedRight;
    }
    @Override
    public void execute() {
        
        Pose2d targetPose = getShuttlePose();
        // Calculate desired angle by subtracting robot theta from target theta.
        Pose2d currentRobotPose2d = DriveTrain.getInstance().getPose();
        double rTheta = currentRobotPose2d.getRotation().getDegrees();
        double turretXOffset = ((Constants.DriveConstants.kWheelBase / 2) - Constants.TurretConstants.turretOffsetX);
        double turretYOffset = ((Constants.DriveConstants.kTrackWidth / -2) - Constants.TurretConstants.turretOffsety);

        ChassisSpeeds currentRobotSpeeds = DriveTrain.getInstance().getRobotRelativeSpeeds();
        double robotXSpeed = currentRobotSpeeds.vxMetersPerSecond * Math.cos(Math.toRadians(rTheta)) - turretYOffset * Math.sin(Math.toRadians(rTheta));
        double robotYSpeed = currentRobotSpeeds.vyMetersPerSecond * Math.cos(Math.toRadians(rTheta)) + turretXOffset * Math.sin(Math.toRadians(rTheta));

        double rY = currentRobotPose2d.getY() + (turretYOffset * Math.cos(Math.toRadians(rTheta))) + turretXOffset * Math.sin(Math.toRadians(rTheta));
        double rX = currentRobotPose2d.getX() + (turretXOffset * Math.cos(Math.toRadians(rTheta))) - turretYOffset * Math.sin(Math.toRadians(rTheta));

        double shotFriction = SmartDashboard.getNumber("Shot Friction", 1.3);
        double tY = targetPose.getY() - (robotYSpeed * shotFriction);
        double tX = targetPose.getX() - (robotXSpeed * shotFriction);

        // System.out.println("Offset X: " + turretXOffset + " Offset Y: " + turretYOffset);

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
