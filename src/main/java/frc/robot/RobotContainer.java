// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.XboxController.Button;
import frc.robot.Constants.OIConstants;
import frc.robot.ProjectileSimulator.GeneratedLUT;
import frc.robot.ProjectileSimulator.LUTEntry;
import frc.robot.ProjectileSimulator.SimParameters;
import frc.robot.commands.PrecisionModeCommand;
import frc.robot.commands.ProfileShootingCommand;
import frc.robot.commands.RaiseIntakeForShootinCommand;
import frc.robot.commands.SetClimberSpeedCommand;
import frc.robot.commands.ToggleIntakePosition;
import frc.robot.commands.ZeroHeading;
import frc.robot.subsystems.Controls;
import frc.robot.subsystems.DriveTrain;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.TurretSubsystem;
import frc.robot.subsystems.Vision;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.AimTurretCommand;
import frc.robot.commands.FeedShooterCommand;
import frc.robot.commands.IntakeCommand;
import frc.robot.commands.ManualIntakeCommand;
import frc.robot.commands.ManualTurretCommand;
import frc.robot.commands.SetTurretAngleOdometryRelative;
import frc.robot.commands.SetTurretAngleTurretRelative;
import frc.robot.commands.SetTurretForAutoCommand;
import frc.robot.commands.ShootCommand;
import frc.robot.commands.SpinAgitatorCommand;
import frc.robot.commands.SpinKickerCommand;
// import frc.robot.commands.ToggleClimberTargetCommand;
import frc.robot.commands.SpinAssistorCommand;
import frc.robot.subsystems.AgitatorSubsystem;
import frc.robot.subsystems.ClimberSubsystem;

import java.io.IOException;
import java.util.Optional;

import org.json.simple.parser.ParseException;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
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
  private final Controls m_controlsSubsystem = new Controls();
  @SuppressWarnings("unused")
  private final Vision m_vision = Vision.getInstance();
  private TurretSubsystem m_turretSubsystem = null;
  private final AgitatorSubsystem m_agitatorSubsystem = AgitatorSubsystem.getInstance();
  private final ClimberSubsystem m_climberSubsystem = ClimberSubsystem.getInstance();

  // The driver's controller
  XboxController m_driverController = new XboxController(OIConstants.kDriverControllerPort);
  XboxController m_operatorController = m_controlsSubsystem.operateController;
  // XboxController m_testController = m_controlsSubsystem.testController;

  private final Field2d m_field = new Field2d();
  
  private final SendableChooser<Command> autoChooser;

  private double profileModifier = 1;
  private double intakeMiddleSetpoint = Constants.IntakeConstants.enumIntakeMiddleFromUp;

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
            SimParameters params = new SimParameters(
            0.215,   // ball mass kg
            0.1501,  // ball diameter mnot wo
            0.47,    // drag coeff (smooth sphere)
            0.2,     // Magnus coeff
            1.225,   // air density kg/m^3
            0.47803,    // exit height from floor, measure from CAD
            0.1016,  // wheel diameter, measure with calipers
            1.83,    // target height, from game manual
            0.5875,     // slip factor (0=no grip, 1=perfect), tune on robot
            79,  // launch angle degrees from horizontal
            0.001,   // sim timestep
            1500, 6500,
            25, 5  // RPM range, search iters, max sim time
        );
            ProjectileSimulator sim = new ProjectileSimulator(params);
        GeneratedLUT lut = sim.generateLUT();
        for (LUTEntry entry : lut.entries()) {
            if (entry.reachable()) {
                System.out.printf("%.2fm -> %.0f RPM, %.3fs TOF%n",
                    entry.distanceM(), entry.rpm(), entry.tof());
            }
        }
      m_turretSubsystem = TurretSubsystem.getInstance(lut);
SmartDashboard.putData("Field", m_field);
SmartDashboard.putNumber("Shot Friction", 1.3);
    // NamedCommands.registerCommand("ToggleClimberCommand",new ToggleClimberTargetCommand());
    NamedCommands.registerCommand("RaiseClimber", new SetClimberSpeedCommand(m_climberSubsystem, Constants.ClimberConstants.climberSpeedUp));
    NamedCommands.registerCommand("LowerClimber", new SetClimberSpeedCommand(m_climberSubsystem, Constants.ClimberConstants.climberSpeedDown));
    NamedCommands.registerCommand("FeedShooterCommand",new FeedShooterCommand(m_agitatorSubsystem, Constants.AgitatorConstants.kickerSpeed,
    Constants.AgitatorConstants.agitatorSpeed, Constants.AgitatorConstants.assistorSpeed));
    NamedCommands.registerCommand("ReverseFeeder",new FeedShooterCommand(m_agitatorSubsystem, Constants.AgitatorConstants.kickerSpeed,
    Constants.AgitatorConstants.agitatorSpeed, Constants.AgitatorConstants.assistorSpeed));
    NamedCommands.registerCommand("IntakeCommand",new IntakeCommand(m_intake, Constants.IntakeConstants.intakeSpeed));
    NamedCommands.registerCommand("ManualTurretCommandLeft",new ManualTurretCommand(m_turretSubsystem, 0.1));
    NamedCommands.registerCommand("ManualTurretCommandRight",new ManualTurretCommand(m_turretSubsystem, -0.1));
    NamedCommands.registerCommand("ManualIntakeCommand",new ManualIntakeCommand(m_intake));
    NamedCommands.registerCommand("PrecisionModeCommand",new PrecisionModeCommand());
    NamedCommands.registerCommand("ToggleIntakePositionCommand",new ToggleIntakePosition());
    NamedCommands.registerCommand("RaiseIntakeForShootinCommand", new RaiseIntakeForShootinCommand());
    NamedCommands.registerCommand("TurretAutoAimOdometryCommand",new AimTurretCommand(m_turretSubsystem));
    NamedCommands.registerCommand("TurretAutoAimCameraCommand",new SetTurretAngleTurretRelative(m_turretSubsystem));
    NamedCommands.registerCommand("ShootCommand",new ShootCommand(m_turretSubsystem, Constants.TurretConstants.autoFlywheelSpeed));
    NamedCommands.registerCommand("StopShooting",new ShootCommand(m_turretSubsystem, 0));
    NamedCommands.registerCommand("ProfileShootCommand",new ProfileShootingCommand(m_turretSubsystem, m_robotDrive,
    getCurrentAlliance() == Alliance.Blue ? Constants.TurretConstants.hubPosBlue : Constants.TurretConstants.hubPosRed, 1));
    NamedCommands.registerCommand("AimTurretLeft", new SetTurretForAutoCommand(m_turretSubsystem, -250, 3000));
    NamedCommands.registerCommand("AimTurretRight", new SetTurretForAutoCommand(m_turretSubsystem, -90, 3000));
    SmartDashboard.putNumber("flywheelTargetSpeed", Constants.TurretConstants.flywheelTargetSpeed);
    // SmartDashboard.putNumber("Distance to Hub", 0);

    SmartDashboard.putNumber("Intake Offset", IntakeSubsystem.offset);
    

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


  @SuppressWarnings("static-access")
  private void configureButtonBindings() {

    // TESTING CONTROLS

    // new JoystickButton(m_testController, Button.kLeftBumper.value).whileTrue(
    //   new ProfileShootingCommand(m_turretSubsystem, m_robotDrive, 
    //   getCurrentAlliance() == Alliance.Blue ? Constants.TurretConstants.hubPosBlue : Constants.TurretConstants.hubPosRed, 1)
    // );

    // AGITATOR MOTOR
    // new JoystickButton(m_testController, Button.kA.value).whileTrue(
    //   new SpinAgitatorCommand(m_agitatorSubsystem,
    //   Constants.AgitatorConstants.agitatorSpeed
    // ));

    //     // KICKER MOTOR
    // new JoystickButton(m_testController, Button.kB.value).whileTrue(
    //   new SpinKickerCommand(m_agitatorSubsystem,
    //   Constants.AgitatorConstants.kickerSpeed
    // ));


    //     // ASSISTOR MOTOR
    // new JoystickButton(m_testController, Button.kX.value).whileTrue(
    //   new SpinAssistorCommand(m_agitatorSubsystem,
    //   Constants.AgitatorConstants.assistorSpeed
    // ));


  // new Trigger(() -> {return m_testController.getRightTriggerAxis() >= 0.1;}).whileTrue(
  //   new ManualIntakeCommand(m_intake, 0.1)
  //  );
  // new Trigger(() -> {return m_testController.getLeftTriggerAxis() >= 0.1;}).whileTrue(
  //   new ManualIntakeCommand(m_intake, -0.1)
  //  );




    // Operator Controls
    // TODO: Add Buttons For Climber Up & Down

    // Raise Climber: operator up dpad
    m_controlsSubsystem.getOperatePOVTrigger(0).whileTrue(
      new SetClimberSpeedCommand(m_climberSubsystem, Constants.ClimberConstants.climberSpeedUp)
    );
      m_controlsSubsystem.getOperatePOVTrigger(0).whileFalse(
      new SetClimberSpeedCommand(m_climberSubsystem, 0)
    );

    // Lower Climber: operator down dpad
    m_controlsSubsystem.getOperatePOVTrigger(180).whileTrue(
      new SetClimberSpeedCommand(m_climberSubsystem, Constants.ClimberConstants.climberSpeedDown)
    );
    m_controlsSubsystem.getOperatePOVTrigger(180).whileFalse(
      new SetClimberSpeedCommand(m_climberSubsystem, 0)
    );

    // Feed Shooter: operator right trigger
    new Trigger(() -> {return m_operatorController.getRightTriggerAxis() >= 0.1;})
      .whileTrue(new FeedShooterCommand(m_agitatorSubsystem, 
        Constants.AgitatorConstants.kickerSpeed,
        Constants.AgitatorConstants.agitatorSpeed,
        Constants.AgitatorConstants.assistorSpeed
      ));

    // Reverse Agitator: operator right bumper
    new JoystickButton(m_operatorController, Button.kRightBumper.value)
      .whileTrue(new FeedShooterCommand(m_agitatorSubsystem, 
        -Constants.AgitatorConstants.kickerSpeed,
        -Constants.AgitatorConstants.agitatorSpeed,
        -Constants.AgitatorConstants.assistorSpeed
      ));

    // Bump down shot profile: Operator left stick
    new JoystickButton(m_operatorController, Button.kLeftStick.value).onTrue(
      Commands.runOnce(() -> m_turretSubsystem.calc.adjustOffset(50))
    );

    // Bump up shot profile: Operator right stick
    new JoystickButton(m_operatorController, Button.kRightStick.value).onTrue(
      Commands.runOnce(() -> m_turretSubsystem.calc.adjustOffset(-50))
    );

    
  
    // Aim Turret and rev flywheel: operator left trigger
    new Trigger(() -> {return m_operatorController.getLeftTriggerAxis() >= 0.1;}).whileTrue(
      new AimTurretCommand(m_turretSubsystem)
    );

    // Rev Flywheel with constant shot
    new JoystickButton(m_operatorController, Button.kLeftBumper.value).whileTrue(
     new ShootCommand(m_turretSubsystem, Constants.TurretConstants.flywheelTargetSpeed)
    );

    // AutoAim Turret and rev flywheel for shuttling: Operator A
    new JoystickButton(m_operatorController, Button.kA.value).whileTrue(
      new SetTurretAngleOdometryRelative(m_turretSubsystem, m_robotDrive, getShuttlePose())
    );
    new JoystickButton(m_operatorController, Button.kA.value).whileTrue(
      new ShootCommand(m_turretSubsystem, Constants.TurretConstants.flywheelTargetSpeed)
    );

    // Spin Turret CCW: operator x
    new JoystickButton(m_operatorController, Button.kX.value).whileTrue(
      new ManualTurretCommand(m_turretSubsystem, -0.07)
    );
    // Spin Turret CCW: operator b
    new JoystickButton(m_operatorController, Button.kB.value).whileTrue(
      new ManualTurretCommand(m_turretSubsystem, 0.07)
    );

    // Toggle Climber: operator y
    // new JoystickButton(m_operatorController, Button.kY.value).onTrue(
    //   new ToggleClimberTargetCommand()
    // );


    // // Toggle Intake: operator left dpad
    m_controlsSubsystem.getOperatePOVTrigger(270).onTrue(
      new ToggleIntakePosition()
    );
    // // Toggle Intake WHILE SHOOTING: operator right dpad
    m_controlsSubsystem.getOperatePOVTrigger(90).onTrue(
      new RaiseIntakeForShootinCommand()
    );

    // Adjust middle intake setpoint
    new JoystickButton(m_operatorController, Button.kStart.value).onTrue(
      new RunCommand(() -> IntakeSubsystem.offset += 0.1)
    );
    new JoystickButton(m_operatorController, Button.kBack.value).onTrue(
      new RunCommand(() -> IntakeSubsystem.offset -= 0.1)
    );

    // // Rumble controllers if camera can see tag
    // if (m_vision.camera1.getAllUnreadResults().isEmpty() || m_vision.camera2.getAllUnreadResults().isEmpty()) {
    //   m_operatorController.setRumble(RumbleType.kBothRumble, 0.3);
    //   m_driverController.setRumble(RumbleType.kBothRumble, 0.3);
    // } else {
    //   m_operatorController.setRumble(RumbleType.kBothRumble, 0);
    //   m_driverController.setRumble(RumbleType.kBothRumble, 0);
    // }


    // Driver Controls

    // Intake: driver left trigger
    new Trigger(() -> {return m_driverController.getLeftTriggerAxis() >= 0.1;})
      .whileTrue((new IntakeCommand(m_intake, Constants.IntakeConstants.intakeSpeed))
    );

    // Precision mode: driver right bumper
    new JoystickButton(m_driverController, Button.kRightBumper.value).whileTrue(
      new PrecisionModeCommand()
    );

    // Lock swerve in X shape: driver X
    new JoystickButton(m_driverController, Button.kX.value).whileTrue(
      new RunCommand(() -> m_robotDrive.setX())
    );

    // Zero heading: driver y
    new JoystickButton(m_driverController, Button.kY.value).onTrue(
      new ZeroHeading()
    );

    // Auto Align
    // Left: driver x button
    //   try {
    //     new JoystickButton(m_driverController, Button.kX.value).onTrue(
    //       AutoBuilder.pathfindThenFollowPath(PathPlannerPath.fromPathFile("Left"),
    //             Constants.DriveConstants.pathConstraints)
    //     );
    //   } catch (FileVersionException | IOException | ParseException e) {
    //     // TODO Auto-generated catch block
    //     e.printStackTrace();
    //   }

    // // Center: driver y button
    //   try {
    //     new JoystickButton(m_driverController, Button.kY.value).onTrue(
    //       AutoBuilder.pathfindThenFollowPath(PathPlannerPath.fromPathFile("Center"),
    //             Constants.DriveConstants.pathConstraints)
    //     );
    //   } catch (FileVersionException | IOException | ParseException e) {
    //     // TODO Auto-generated catch block
    //     e.printStackTrace();
    //   }

    // // Right: driver b button
    //   try {
    //     new JoystickButton(m_driverController, Button.kB.value).onTrue(
    //       AutoBuilder.pathfindThenFollowPath(PathPlannerPath.fromPathFile("Right"),
    //             Constants.DriveConstants.pathConstraints)
    //     );
    //   } catch (FileVersionException | IOException | ParseException e) {
    //     // TODO Auto-generated catch block
    //     e.printStackTrace();
    //   }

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

  public static Alliance getCurrentAlliance() {
    Optional<Alliance> alliance = DriverStation.getAlliance();
    currentAlliance = alliance.get();
    return alliance.get();
  }

  public static Pose2d shuttlePose = new Pose2d();
  private Pose2d getShuttlePose() {
    if (getCurrentAlliance() == Alliance.Blue) {
      if (m_robotDrive.getPose().getY() <= FieldConstants.LinesHorizontal.center) {
        shuttlePose = Constants.TurretConstants.shuttlePoseBlueLeft;
      } else {
        shuttlePose = Constants.TurretConstants.shuttlePoseBlueRight;
      }
    } else if (getCurrentAlliance() == Alliance.Red) {
      if (m_robotDrive.getPose().getY() <= FieldConstants.LinesHorizontal.center) {
        shuttlePose = Constants.TurretConstants.shuttlePoseRedLeft;
      } else {
        shuttlePose = Constants.TurretConstants.shuttlePoseRedRight;
      }
    }
    return shuttlePose;
  }
}
