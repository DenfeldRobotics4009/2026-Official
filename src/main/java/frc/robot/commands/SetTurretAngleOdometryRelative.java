package frc.robot.commands;


import frc.robot.subsystems.TurretSubsystem;
import frc.robot.Constants;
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

    }

    @Override
    public void execute() {
        Pose2d currentRobotPose2d = m_driveTrain.getPose();
        ChassisSpeeds currentRobotSpeeds = m_driveTrain.getRobotRelativeSpeeds();
        
        double robotXSpeed = currentRobotSpeeds.vxMetersPerSecond;
        double robotYSpeed = currentRobotSpeeds.vyMetersPerSecond;
        double shotTime = Constants.TurretConstants.shotTimeSeconds;

        Translation2d robotDisplacement = new Translation2d(robotXSpeed * shotTime, robotYSpeed * shotTime);
        Translation2d fieldDisplacement = robotDisplacement.rotateBy(currentRobotPose2d.getRotation());

        Translation2d leadAdjustedTarget = targetPose.getTranslation().minus(fieldDisplacement);



        // Calculate desired angle by subtracting robot theta from target theta.
        double tY = leadAdjustedTarget.getY();
        double tX = leadAdjustedTarget.getX();
        double rY = currentRobotPose2d.getY();
        double rX = currentRobotPose2d.getX();

        double hubDirectionFieldOrientated = Math.toDegrees(Math.atan2(tY - rY, tX - rX)); // -180..180

        m_turretSubsystem.setFieldRelativeSetpoint(hubDirectionFieldOrientated);
    }

    @Override
    public void initialize() {
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
