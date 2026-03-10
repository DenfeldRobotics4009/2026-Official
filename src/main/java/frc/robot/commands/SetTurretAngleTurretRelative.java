package frc.robot.commands;


import frc.robot.Constants;
import frc.robot.Constants.TurretConstants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.TurretSubsystem;

import java.util.Optional;

import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;

public class SetTurretAngleTurretRelative extends Command {
    private TurretSubsystem m_turretSubsystem;

    public SetTurretAngleTurretRelative(TurretSubsystem turretSubsystem) {
        this.m_turretSubsystem = turretSubsystem;
        
        addRequirements(m_turretSubsystem);
    }

    @Override
    public void end(boolean interrupted) {

    }

    @Override
    public void execute() {
        //get the tag position
        Optional<PhotonTrackedTarget> maybeTarget = m_turretSubsystem.getBestHubTarget();
        if (maybeTarget.isEmpty()) {
            return; // no target, do nothing or fallback
        }
        PhotonTrackedTarget target = maybeTarget.get();
        Transform3d cameraToTag = target.getBestCameraToTarget();
        Optional<Pose3d> maybeTagPose = Constants.Vision.kTagLayout.getTagPose(target.getFiducialId());
        if (maybeTagPose.isEmpty()) {
            return; // unknown tag id
        }
        Pose3d tagPoseField = maybeTagPose.get(); 
        //get camera position field ralative
        Pose3d cameraPoseField = tagPoseField.transformBy(cameraToTag.inverse());
        //get the turrets position field relative
        Pose3d turretPoseField = cameraPoseField.transformBy(TurretConstants.turretToCamera.inverse());

        Pose2d hubPose = (RobotContainer.currentAlliance == Alliance.Red) ? Constants.TurretConstants.hubPosRed : Constants.TurretConstants.hubPosBlue;

        // turret center position (field)
        double turretX = turretPoseField.getX();
        double turretY = turretPoseField.getY();

        // target (hub) position (field)
        double hubX = hubPose.getX();
        double hubY = hubPose.getY();

        // compute bearing in field frame
        double bearingFieldRad = Math.atan2(hubY - turretY, hubX - turretX); // radians
        double bearingFieldDeg = Math.toDegrees(bearingFieldRad);

        // Option A: send field-relative bearing to turret (your API will convert)
        m_turretSubsystem.setFieldRelativeSetpoint(bearingFieldDeg);
        
    }

    @Override
    public void initialize() {
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
