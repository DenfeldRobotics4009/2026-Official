// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean
 * constants. This class should not be used for any other purpose. All constants
 * should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
      public static class Vision {
        // Camera transforms from robot center
        public static final Transform3d kRobotToLeftCam = 
                new Transform3d(new Translation3d(0.0512, 0.2978, 0.), new Rotation3d(0, 0, Math.PI /2));
        public static final Transform3d kRobotToRightCam =
                new Transform3d(new Translation3d(0.0635, -0.301, 0.42545), new Rotation3d(0, 0, -(Math.PI / 2)));
        public static final Transform3d kRobotToFrontCam =
                new Transform3d(new Translation3d(0.0243, -0.2873, 0.48895), new Rotation3d(0, 0, 0));
        public static final Transform3d kRobotToBackCam =
                new Transform3d(new Translation3d(0.02876, 0.219, 0.47625), new Rotation3d(0, 0, Math.PI));

        // The layout of the AprilTags on the field
        public static final AprilTagFieldLayout kTagLayout =
                AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

        // The standard deviations of our vision estimated poses, which affect correction rate
        // (Fake values. Experiment and determine estimation noise on an actual robot.)
        public static final Matrix<N3, N1> kSingleTagStdDevs = VecBuilder.fill(8, 8, 16);
        public static final Matrix<N3, N1> kMultiTagStdDevs = VecBuilder.fill(0.5, 0.5, 4); 
    }

    
  public static final class DriveConstants {
    // Driving Parameters - Note that these are not the maximum capable speeds of
    // the robot, rather the allowed maximum speeds
    public static final double kMaxSpeedMetersPerSecond = 8;
    public static final double kMaxAngularSpeed = 2 * Math.PI; // radians per second

    // Auto align constraints
    public static final PathConstraints pathConstraints = new PathConstraints(3, 5, 2*Math.PI, 3*Math.PI);

    // Chassis configuration
    public static final double kTrackWidth = Units.inchesToMeters(23.75); //TODO: find width and yeah
    // Distance between centers of right and left wheels on robot
    public static final double kWheelBase = Units.inchesToMeters(23.5);
    // Distance between front and back wheels on robot
    public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
        new Translation2d(kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));

    // Angular offsets of the modules relative to the chassis in radians
    public static final double kFrontLeftChassisAngularOffset = -Math.PI / 2;
    public static final double kFrontRightChassisAngularOffset = 0;
    public static final double kBackLeftChassisAngularOffset = Math.PI;
    public static final double kBackRightChassisAngularOffset = Math.PI / 2;

    // SPARK MAX CAN IDs
    public static final int kFrontLeftDrivingCanId = 6;
    public static final int kRearLeftDrivingCanId = 9;
    public static final int kFrontRightDrivingCanId = 7;
    public static final int kRearRightDrivingCanId = 8;

    public static final int kFrontLeftTurningCanId = 2;
    public static final int kRearLeftTurningCanId = 5;
    public static final int kFrontRightTurningCanId = 3;
    public static final int kRearRightTurningCanId = 4;

    public static final double precisionModeSpeed = 0.1;

    public static final boolean kGyroReversed = true;
  }

  public static final class ModuleConstants {
    // The MAXSwerve module can be configured with one of three pinion gears: 12T,
    // 13T, or 14T. This changes the drive speed of the module (a pinion gear with
    // more teeth will result in a robot that drives faster).
    public static final int kDrivingMotorPinionTeeth = 14;

    // Calculations required for driving motor conversion factors and feed forward
    public static final double kDrivingMotorFreeSpeedRps = NeoMotorConstants.kFreeSpeedRpm / 60;
    public static final double kWheelDiameterMeters = 0.0762;
    public static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
    // 45 teeth on the wheel's bevel gear, 22 teeth on the first-stage spur gear, 15
    // teeth on the bevel pinion
    public static final double kDrivingMotorReduction = (45.0 * 22) / (kDrivingMotorPinionTeeth * 15);
    public static final double kDriveWheelFreeSpeedRps = (kDrivingMotorFreeSpeedRps * kWheelCircumferenceMeters)
        / kDrivingMotorReduction;
  }
  public static final class IntakeConstants {
    public static final int ArmMotorID = 11;
    public static final int ArmFollowerMotorID = 10;
    public static final int FuelIntakingMotorID = 12; 
    public static final double enumIntakeUP = 0.15; //0.05;
    public static final double enumIntakeDOWN = 1.65; //1.15; 
    public static final double enumIntakeMiddleFromUp = 0.6;
    public static final double enumIntakeMiddleFromDown = 0.6; 

    public static final double deadzoneUP = 0.22; //0.2;
    public static final double deadzoneDOWN = 1.6; //1.15;
    
    public static final double intakeSpeed = -.95;
    public static final double outakeSpeed = -.2;

    public static final double armRotationSpeedDown = 0.08;
    public static final double armRotationSpeedUp = -0.2;

    public static final double armkF = 0.075; //0.175; // TODO: tune
    public static final double armOffsetTolerance = 0.1;
    public static final double armZeroOffset = 0.19;
  }
  public static final class OIConstants {
    public static final int kDriverControllerPort = 0;
    public static final double kDriveDeadband = 0.15;
  }

  public static final class AutoConstants {
    public static final double kMaxSpeedMetersPerSecond = 3; //TODO: find max speed and whatnot
    public static final double kMaxAccelerationMetersPerSecondSquared = 3;
    public static final double kMaxAngularSpeedRadiansPerSecond = Math.PI;
    public static final double kMaxAngularSpeedRadiansPerSecondSquared = Math.PI;

    public static final double kPXController = 1;
    public static final double kPYController = 1;
    public static final double kPThetaController = 1;

    // Constraint for the motion profiled robot angle controller
    public static final TrapezoidProfile.Constraints kThetaControllerConstraints = new TrapezoidProfile.Constraints(
        kMaxAngularSpeedRadiansPerSecond, kMaxAngularSpeedRadiansPerSecondSquared);
      // Load the RobotConfig from the GUI settings. You should probably
    // store this in your Constants file
}

  public static final class NeoMotorConstants {
    public static final double kFreeSpeedRpm = 5676;
  }

  public static final class ClimberConstants {
    public static final int ClimberMotorID = 14;
    
    public static final double enumClimberDOWN = 0;
    public static final double enumClimberUP = 0; // TODO: tune

    public static final double maxExtension = 0;
    public static final double maxSpeed = 0;

    public static final double climberSpeedUp = 0.5;
    public static final double climberSpeedDown = -0.8;    
  }

  public static final class TurretConstants {
    public static final int turretFlywheelID = 15;
    public static final double flywheelTargetSpeed = 2000;
    public static final double autoFlywheelSpeed =  3000;
    public static final double shuttleFlywheelSpeed =  3600;
    public static final double turretOffsetX = 0.1707;
    public static final double turretOffsety = -0.168;

    public static final int hoodID = 20;
    public static final double maxHoodAngleDegrees = 45;
    public static final double minHoodAngleDegrees = 0;

    public static final int turretID = 16;
    public static final double gravity = 9.8;
    public static final double yPos = 1.82;
    public static final double startAngle = 0;

    public static final double maxTurretSpeed = 0.60; // TODO: tune
    public static final double maxTurretAngleDegrees = 75;
    public static final double minTurretAngleDegrees = -256;
    public static double turretDeadzone = 360 - (maxTurretAngleDegrees - minTurretAngleDegrees);

    public static final Transform3d turretToCamera = new Transform3d(
        new Translation3d(0.0, 0.127, 0.0), 
        new Rotation3d(Math.toRadians(-10.0), 0.0, 0.0) 
    );

    // public static final Pose2d hubPosRedPractice = new Pose2d(new Translation2d(12,4.65), new Rotation2d());
    // public static final Pose2d hubPosBluePractice = new Pose2d(new Translation2d(4.6,4.0), new Rotation2d());

    // public static final Pose2d hubPosRed = new Pose2d(new Translation2d(11.919,4.029), new Rotation2d());
    // public static final Pose2d hubPosBlue = new Pose2d(new Translation2d(4.22,4.2), new Rotation2d());
    //public static final Pose2d hubPosBlue = new Pose2d(new Translation2d(4.22,3.53), new Rotation2d());
    public static final Pose2d hubPosBlue = new Pose2d(FieldConstants.LinesVertical.hubCenter, FieldConstants.LinesHorizontal.center, new Rotation2d());
    public static final Pose2d hubPosRed = new Pose2d(FieldConstants.LinesVertical.oppHubCenter, FieldConstants.LinesHorizontal.center, new Rotation2d());

    public static final Pose2d shuttlePoseBlueLeft = new Pose2d(2, 1.5, new Rotation2d());
    public static final Pose2d shuttlePoseBlueRight = new Pose2d(2, 6.5, new Rotation2d());
    public static final Pose2d shuttlePoseRedLeft = new Pose2d(14.5, 1.5, new Rotation2d());
    public static final Pose2d shuttlePoseRedRight = new Pose2d(14.5, 6.5, new Rotation2d());

    public static final double shotTimeSeconds = 1;
    public static final double rotationalFeedforwards = 0;
  }

  public static final class AgitatorConstants{
    public static final int kickerID = 17;
    public static final int agitatorID = 18;
    public static final int assistorID = 19;


    public static final double kickerSpeed = 3000;
    public static final double agitatorSpeed = -.5;
    public static final double assistorSpeed = .5;
  }

}
