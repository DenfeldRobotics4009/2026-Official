// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.trajectory.TrajectoryConfig;
import edu.wpi.first.math.trajectory.TrajectoryGenerator;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.XboxController.Button;
import frc.robot.Configs.Intake;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.commands.ManualHopperTargetCommand;
import frc.robot.commands.PrecisionModeCommand;
import frc.robot.commands.SetIntakePosition;
import frc.robot.commands.ResetHeading;
import frc.robot.commands.SetIntakePosition;
import frc.robot.commands.ToggleClimberTargetCommand;
import frc.robot.commands.ToggleHopperTargetCommand;
import frc.robot.commands.ZeroHeading;
import frc.robot.subsystems.Controls;
import frc.robot.subsystems.DriveTrain;
import frc.robot.subsystems.HopperSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.TurretSubsystem;
import frc.robot.subsystems.Vision;
import frc.robot.subsystems.Vision.EstimateConsumer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SwerveControllerCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.FeedShooterCommand;
import frc.robot.commands.IntakeCommand;
import frc.robot.commands.IntakeCommand;
import frc.robot.commands.ManualTurretCommand;
import frc.robot.commands.SetTurretAngleOdometryRelative;
import frc.robot.commands.SetTurretAngleTurretRelative;
import frc.robot.commands.ShootCommand;

import frc.robot.subsystems.AgitatorSubsystem;

import java.io.IOException;
import java.util.List;
import java.util.Optional;

import org.json.simple.parser.ParseException;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathfindThenFollowPath;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FileVersionException;

/*
 * This class is where the bulk of the robot should be declared.  Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls).  Instead, the structure of the robot
 * (including subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems
  private final DriveTrain m_robotDrive = DriveTrain.getInstance();
  private final IntakeSubsystem m_intake = IntakeSubsystem.getInstance();
  private final HopperSubsystem m_hopperSubsystem = HopperSubsystem.getInstance();
  private final Controls m_controlsSubsystem = new Controls();
  private final Vision m_vision = new Vision(null);
  private final TurretSubsystem m_turretSubsystem = TurretSubsystem.getInstance();
  private final AgitatorSubsystem m_agitatorSubsystem = AgitatorSubsystem.getInstance();

  // The driver's controller
  XboxController m_driverController = new XboxController(OIConstants.kDriverControllerPort);
  XboxController m_operatorController = m_controlsSubsystem.operateController;

  private final Field2d m_field = new Field2d();
  
  private final SendableChooser<Command> autoChooser;

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
SmartDashboard.putData("Field", m_field);
    NamedCommands.registerCommand("ToggleHopperCommand",new ToggleHopperTargetCommand());
    NamedCommands.registerCommand("ToggleClimberCommand",new ToggleClimberTargetCommand());
    NamedCommands.registerCommand("FeedShooterCommand",new FeedShooterCommand(m_agitatorSubsystem, 0, 0, 0));
    NamedCommands.registerCommand("IntakeCommand",new IntakeCommand(m_intake));
    NamedCommands.registerCommand("ManualTurretCommandLeft",new ManualTurretCommand(m_turretSubsystem, 0.1));
    NamedCommands.registerCommand("ManualTurretCommandRight",new ManualTurretCommand(m_turretSubsystem, -0.1));
    NamedCommands.registerCommand("PrecisionModeCommand",new PrecisionModeCommand());
    NamedCommands.registerCommand("ToggleIntakePositionCommand",new SetIntakePosition());
    NamedCommands.registerCommand("TurretAutoAimOdometryCommand",new SetTurretAngleOdometryRelative(m_turretSubsystem, m_robotDrive,
    getCurrentAlliance() == Alliance.Blue ? Constants.TurretConstants.hubPosBlue : Constants.TurretConstants.hubPosRed));
    NamedCommands.registerCommand("TurretAutoAimCameraCommand",new SetTurretAngleTurretRelative(m_turretSubsystem));
    NamedCommands.registerCommand("ShootCommand",new ShootCommand(m_turretSubsystem, 0));


    // Configure the button bindings
    configureButtonBindings();

    // Configure default commands
    m_robotDrive.setDefaultCommand(
        // The left stick controls translation of the robot.
        // Turning is controlled by the X axis of the right stick.
        new RunCommand(
            () -> m_robotDrive.drive(
                -MathUtil.applyDeadband(m_driverController.getLeftY(), OIConstants.kDriveDeadband),
                -MathUtil.applyDeadband(m_driverController.getLeftX(), OIConstants.kDriveDeadband),
                -MathUtil.applyDeadband(m_driverController.getRightX(), OIConstants.kDriveDeadband),
                true),
            m_robotDrive));

        // Build an auto chooser. This will use Commands.none() as the default option.
        autoChooser = AutoBuilder.buildAutoChooser();

        // Another option that allows you to specify the default auto by its name
        // autoChooser = AutoBuilder.buildAutoChooser("My Default Auto");

        SmartDashboard.putData("Auto Chooser", autoChooser);
  }

  private void configureButtonBindings() {

    // Operator Controls

    // Run Intake: operator left trigger
    new Trigger(() -> {return m_operatorController.getLeftTriggerAxis() >= 0.1;})
      .whileTrue(new IntakeCommand(m_intake));

    // Feed Shooter: operator right trigger
    new Trigger(() -> {return m_operatorController.getRightTriggerAxis() >= 0.1;})
      .whileTrue(new FeedShooterCommand(m_agitatorSubsystem, 
        Constants.AgitatorConstants.feederSpeed,
        Constants.AgitatorConstants.agitatorSpeed,
        Constants.AgitatorConstants.kickerSpeed
      ));

    // Rev Flywheel: operator left bumper
    new JoystickButton(m_operatorController, Button.kLeftBumper.value).whileTrue(
      new ShootCommand(m_turretSubsystem, Constants.TurretConstants.flywheelTargetSpeed)
    ).whileFalse(new ShootCommand(m_turretSubsystem, 0));

    // Auto-aim Turret: operator right bumper
    new JoystickButton(m_operatorController, Button.kRightBumper.value).whileTrue(
      new SetTurretAngleOdometryRelative(m_turretSubsystem, m_robotDrive, 
        getCurrentAlliance() == Alliance.Blue ? Constants.TurretConstants.hubPosBlue : Constants.TurretConstants.hubPosRed)
    );

    // Spin Turret CCW: operator x
    new JoystickButton(m_operatorController, Button.kX.value).whileTrue(
      new ManualTurretCommand(m_turretSubsystem, -0.07)
    );
    // Spin Turret CCW: operator b
    new JoystickButton(m_operatorController, Button.kB.value).whileTrue(
      new ManualTurretCommand(m_turretSubsystem, 0.07)
    );

    // Toggle Hopper: operator up dpad
    m_controlsSubsystem.getOperatePOVTrigger(0).onTrue(
      new ToggleClimberTargetCommand()
    );

    // Toggle Intake: operator down dpad
    m_controlsSubsystem.getOperatePOVTrigger(180).onTrue(
      new SetIntakePosition()
    );

    // Driver Controls

    // Precision mode: driver right bumper
    new JoystickButton(m_driverController, Button.kLeftBumper.value).whileTrue(
      new PrecisionModeCommand()
    );

    // Zero heading: driver start
    new JoystickButton(m_driverController, Button.kRightBumper.value).onTrue(
      new ResetHeading()
    );

    // Auto Align
    // Left: driver x button
      try {
        new JoystickButton(m_driverController, Button.kX.value).onTrue(
          AutoBuilder.pathfindThenFollowPath(PathPlannerPath.fromPathFile("Left"),
                Constants.DriveConstants.pathConstraints)
        );
      } catch (FileVersionException | IOException | ParseException e) {
        // TODO Auto-generated catch block
        e.printStackTrace();
      }

    // Center: driver y button
      try {
        new JoystickButton(m_driverController, Button.kY.value).onTrue(
          AutoBuilder.pathfindThenFollowPath(PathPlannerPath.fromPathFile("Center"),
                Constants.DriveConstants.pathConstraints)
        );
      } catch (FileVersionException | IOException | ParseException e) {
        // TODO Auto-generated catch block
        e.printStackTrace();
      }

    // Right: driver b button
      try {
        new JoystickButton(m_driverController, Button.kB.value).onTrue(
          AutoBuilder.pathfindThenFollowPath(PathPlannerPath.fromPathFile("Right"),
                Constants.DriveConstants.pathConstraints)
        );
      } catch (FileVersionException | IOException | ParseException e) {
        // TODO Auto-generated catch block
        e.printStackTrace();
      }

      // Cancel auto align - driver A
      // new JoystickButton(m_driverController, Button.kA.value).whileTrue(
      //   new RunCommand(() -> m_robotDrive.getCurrentCommand().cancel())
      // );

    // Set turret to target blue hub pose using odometry
    // new JoystickButton(m_controlsSubsystem.operateController, Button.kY.value).whileTrue(
    //   new SetTurretAngleOdometryRelative(m_turretSubsystem, m_robotDrive,
    //     getCurrentAlliance() == Alliance.Blue ? Constants.TurretConstants.hubPosBlue : Constants.TurretConstants.hubPosRed)
    // );
    // // Set turret to apriltag pose using turret camera
    // new JoystickButton(m_controlsSubsystem.operateController, Button.kB.value).whileTrue(
    //   new SetTurretAngleTurretRelative(m_turretSubsystem)
    // );

    // new JoystickButton(m_controlsSubsystem.operateController, Button.kA.value)
    // .whileTrue(
    //   new SetTurretAngle(m_turretSubsystem, 0)
    // );

    // manually adjust turret using bumpers
    // new JoystickButton(m_controlsSubsystem.operateController, Button.kLeftBumper.value).whileTrue(
    //     new ManualTurretCommand(m_turretSubsystem, 0.07)
    // );
    // new JoystickButton(m_controlsSubsystem.operateController, Button.kRightBumper.value).whileTrue(
    //   new ManualTurretCommand(m_turretSubsystem, -0.07)
    // );
    //   new JoystickButton(m_controlsSubsystem.operateController, XboxController.Button.kY.value).whileTrue(
    //     (new ToggleHopperTargetCommand())
    // );
    //   new JoystickButton(m_controlsSubsystem.operateController, XboxController.Button.kA.value).whileTrue(
    //     (new ManualHopperTargetCommand(m_hopperSubsystem, 0.2))
    // );
    //       new JoystickButton(m_controlsSubsystem.operateController, XboxController.Button.kB.value).whileTrue(
    //     (new ManualHopperTargetCommand(m_hopperSubsystem, -0.2))
    // );
    
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  public static Alliance currentAlliance = Alliance.Red;

  public Alliance getCurrentAlliance() {
    Optional<Alliance> alliance = DriverStation.getAlliance();
    currentAlliance = alliance.get();
    return alliance.get();
  }
}
