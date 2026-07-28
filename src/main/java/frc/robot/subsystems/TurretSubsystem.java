package frc.robot.subsystems;

import java.util.Optional;

import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.ShotCalculator;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.TurretConstants;
import frc.robot.ProjectileSimulator;
import frc.robot.ProjectileSimulator.GeneratedLUT;
import frc.robot.ProjectileSimulator.LUTEntry;
import frc.robot.ProjectileSimulator.SimParameters;

public class TurretSubsystem extends SubsystemBase{
    private SparkFlex flywheelMotor;
    public final SparkClosedLoopController flywheelClosedLoopController;


    private SparkMax turretMotor;
    private PIDController turretPidController;

    // private SparkMax hoodMotor;
    // public final SparkClosedLoopController hoodClosedLoopController;

    private double flywheelSetpoint = 0.0;
    
    private static TurretSubsystem instance;

    private PhotonCamera aimCamera = new PhotonCamera("AimCamera");

    public ShotCalculator calc;
    public Field2d m_field = new Field2d(); 
    public boolean adjusted = false;

    public static TurretSubsystem getInstance(GeneratedLUT lut) {
        if (instance == null) {
          instance = new TurretSubsystem(lut);
        }
        return instance;
    }

    public static TurretSubsystem getInstance() {
        return instance;
    }

    

    public TurretSubsystem(GeneratedLUT lut) {

        this.flywheelMotor = new SparkFlex(
            Constants.TurretConstants.turretFlywheelID, MotorType.kBrushless);
        this.flywheelClosedLoopController = flywheelMotor.getClosedLoopController();
        flywheelMotor.configure(Configs.Turret.shooterFlywheelConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        this.turretMotor = new SparkMax(
            Constants.TurretConstants.turretID, MotorType.kBrushless);

        turretMotor.configure(Configs.Turret.turretRotationConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        turretMotor.getAlternateEncoder().setPosition(Constants.TurretConstants.startAngle);
        turretPidController = new PIDController(0.02, 0, 0.000375);

        // this.hoodMotor = new SparkMax(
        //     Constants.TurretConstants.hoodID, MotorType.kBrushless);
        // this.hoodClosedLoopController = hoodMotor.getClosedLoopController();
        // hoodMotor.configure(Configs.Turret.hoodConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        // hoodClosedLoopController.setSetpoint(Constants.TurretConstants.minHoodAngleDegrees, ControlType.kPosition);
        
        ShotCalculator.Config config = new ShotCalculator.Config();
        config.launcherOffsetX = Constants.TurretConstants.turretOffsetX;  // meters forward of robot center
        config.launcherOffsetY = Constants.TurretConstants.turretOffsety;   // meters left of center
        config.phaseDelayMs = 25;
        config.mechLatencyMs = 25;
        config.maxTiltDeg = 5;
        config.headingSpeedScalar = 1;
        config.headingReferenceDistance = 2;
        config.headingMaxErrorRad = Math.PI *2;
    
        calc = new ShotCalculator(config);
    
        // load your shooter LUT (from ProjectileSimulator or hand-tuned)
        for (var entry : lut.entries()) {
            if (entry.reachable()) {
                calc.loadLUTEntry(entry.distanceM(), entry.rpm(), entry.tof());
                System.out.println("reachable");
            }
        }
    }

    public double getTurretEncoderValue() {
        return turretMotor.getAlternateEncoder().getPosition();
    }

    public double getFlywheelSetpoint(){
        return flywheelSetpoint;
    }

    // set flywheel velocity setpoint using closed loop controller
    public void setFlywheelSpeed(double targetSpeed){
        flywheelClosedLoopController.setSetpoint(targetSpeed, ControlType.kMAXMotionVelocityControl);
    }

    public double getFlywheelSpeed() {
        return flywheelMotor.getEncoder().getVelocity();
    }
    

    public void setTurretSpeed(double newspeed){
        turretMotor.set(newspeed);
    }

    

    private void pushToSmartDashboard() {
        SmartDashboard.putNumber("Current Flywheel Applied Output", flywheelMotor.getAppliedOutput());
        SmartDashboard.putNumber("Flywheel Setpoint", flywheelClosedLoopController.getSetpoint());
        
        SmartDashboard.putNumber("Flywheel Speed", flywheelMotor.getEncoder().getVelocity());

        SmartDashboard.putNumber("Target Flywheel Speed", Constants.TurretConstants.flywheelTargetSpeed);
        SmartDashboard.putNumber("Turret Encoder value", getTurretEncoderValue());
        SmartDashboard.putNumber("Turret SetPoint", turretPidController.getSetpoint());
    }
    // ensure our setpoint is within our degrees of rotation in constants
    public double validateDegrees(double desiredrotation) {
        //force it to be between -360 and 360. Add 360 and do it again to force positive
        final double max = TurretConstants.maxTurretAngleDegrees;
        final double min = TurretConstants.minTurretAngleDegrees;
        
        double rotation = ((desiredrotation % 360.0) + 360.0) % 360.0;
        double mapped = 0;
        if(rotation < max){
            mapped = rotation;
        }else if(rotation > max + TurretConstants.turretDeadzone) {
            mapped = rotation - 360;
        } else{
            //if in deadzone, return closer of the two bounds
            mapped = (rotation - max <= max + TurretConstants.turretDeadzone - rotation) ? max : min;
        }
        //sanity check to keep it in the range, should be redundant
        mapped = Math.max(min, Math.min(max, mapped));
        return mapped;

    }

    public double validateHoodDegrees(double desiredAngle) {
        final double max = Constants.TurretConstants.maxHoodAngleDegrees;
        final double min = Constants.TurretConstants.minHoodAngleDegrees;
        double finalAngle;
        if (desiredAngle > max) {
            finalAngle = max;
        } else if (desiredAngle < min) {
            finalAngle = min;
        } else {
            finalAngle = desiredAngle;
        }
        finalAngle = Math.max(min, Math.min(max, finalAngle));
        return finalAngle;
    }

    public void stopTurretMotorFromSpinning() {
        turretMotor.set(0);
    }

    // public void setHoodSetpoint(double hoodAngle) {
    //     hoodClosedLoopController.setSetpoint(validateHoodDegrees(hoodAngle), ControlType.kPosition);
    // }

    public void setRobotRelativeSetpoint(double turretAngle) {
        double validDegrees = validateDegrees(turretAngle);
        turretPidController.setSetpoint(validDegrees);
    }

    public void setFieldRelativeSetpoint(double turretAngle) {
        double robotAngle = DriveTrain.getInstance().getPose().getRotation().getDegrees();
        double targetAngle = turretAngle - robotAngle;
        double validDegrees = validateDegrees(targetAngle);
        turretPidController.setSetpoint(validDegrees);
    }

    public Pose2d getTurretPose2d() {
        double turretXOffset = Constants.TurretConstants.turretOffsetX;
        double turretYOffset = Constants.TurretConstants.turretOffsety;
        double rTheta = DriveTrain.getInstance().getPose().getRotation().getDegrees();
        double turretX = DriveTrain.getInstance().getPose().getX() + (turretXOffset * Math.cos(Math.toRadians(rTheta))) - turretYOffset * Math.sin(Math.toRadians(rTheta));
        double turretY = DriveTrain.getInstance().getPose().getY() + (turretYOffset * Math.cos(Math.toRadians(rTheta))) + turretXOffset * Math.sin(Math.toRadians(rTheta));
        Pose2d turretPose = new Pose2d(turretX, turretY, Rotation2d.fromDegrees(getTurretEncoderValue() + rTheta));
        return turretPose;
    }

    public void calculateShotProfile() {
        ShotCalculator.ShotInputs inputs = new ShotCalculator.ShotInputs(
            getTurretPose2d(), DriveTrain.getInstance().getFieldRelativeSpeeds(), DriveTrain.getInstance().getRobotRelativeSpeeds(),
            (onBlueAlliance()? Constants.TurretConstants.hubPosBlue : Constants.TurretConstants.hubPosRed).getTranslation(),
            onBlueAlliance()? new Translation2d(1, 0) : new Translation2d(-1,0),
            0.9,
            DriveTrain.getInstance().m_gyro.getPitch(),
            DriveTrain.getInstance().m_gyro.getRoll()
        );
        ShotCalculator.LaunchParameters result = calc.calculate(inputs);
        if (result.isValid() && result.confidence() > 50) {
            setFlywheelSpeed(result.rpm());
            setFieldRelativeSetpoint(result.driveAngle().getDegrees());
        }
        if (RobotContainer.isAuto) {
            calc.setOffset(-25);
        } else  {
            // account for flywheel/ramp position
            if (TurretSubsystem.getInstance().getTurretEncoderValue() <= 80 &&
                TurretSubsystem.getInstance().getTurretEncoderValue() >= -80 &&
                adjusted == false) {
                calc.setOffset(0);
                adjusted = true;
            } else if ((TurretSubsystem.getInstance().getTurretEncoderValue() > 80 ||
                TurretSubsystem.getInstance().getTurretEncoderValue() < -80) &&
                adjusted == true) {
                calc.setOffset(-200);
                adjusted = false;
            }
        }

        SmartDashboard.putNumber("Target turret angle", result.driveAngle().getDegrees());
        SmartDashboard.putNumber("Target flywheel rpm", result.rpm());
        SmartDashboard.putBoolean("Result is valid", result.isValid());
    }

    public void calculateTurretMotion(){
        double turretPower = turretPidController.calculate(getTurretEncoderValue());
        turretPower = Math.max(-TurretConstants.maxTurretSpeed, Math.min(TurretConstants.maxTurretSpeed, turretPower));

        if(getTurretEncoderValue() > Constants.TurretConstants.maxTurretAngleDegrees - 2 && turretPower > 0) {
            setTurretSpeed(0);
            return;
        }
        if(getTurretEncoderValue() < Constants.TurretConstants.minTurretAngleDegrees + 2 && turretPower < 0) {
            setTurretSpeed(0);
            return;
        }
        
        
        SmartDashboard.putNumber("Turret Power Calculation", turretPower);
        setTurretSpeed(turretPower);
    }

    private boolean onBlueAlliance() {
        return RobotContainer.getCurrentAlliance() == Alliance.Blue;
    }

    @Override
    public void periodic() {
       
        pushToSmartDashboard();
       // System.out.println("Current Position: " + getTurretEncoderValue());
    SmartDashboard.putData("TurretField", m_field);
    m_field.setRobotPose(getTurretPose2d().getX(), getTurretPose2d().getY(), getTurretPose2d().getRotation());


    }


    // get best target to use for turret aiming
    public Optional<PhotonTrackedTarget> getBestHubTarget() {
        PhotonPipelineResult result = aimCamera.getLatestResult();
        if (!result.hasTargets()) {
            // no tags visible -> fallback (odometry-based aim or do nothing)
            return Optional.empty();
        }
        PhotonTrackedTarget tgt = result.getBestTarget();
        result.getTargets().forEach(t -> System.out.println("Tag ID: " + t.getFiducialId() + " Distance: " + t.getBestCameraToTarget().getTranslation().getNorm()));
        double ambiguity = tgt.getPoseAmbiguity(); // 0 is good, higher is worse
        if (ambiguity > 0.4) { // choose a threshold after testing
            return Optional.empty(); // too ambiguous, skip
        }
        return Optional.of(tgt);
        
    }
}
