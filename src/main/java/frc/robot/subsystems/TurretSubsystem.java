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
    

    public static  TurretSubsystem getInstance() {
        if (instance == null) {
          instance = new TurretSubsystem();
        }
        return instance;
    }

    

    public TurretSubsystem() {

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

        SimParameters params = new SimParameters(
        0.215,   // ball mass kg
        0.1501,  // ball diameter m
        0.47,    // drag coeff (smooth sphere)
        0.2,     // Magnus coeff
        1.225,   // air density kg/m^3
        0.43,    // exit height from floor, measure from CAD
        0.1016,  // wheel diameter, measure with calipers
        1.83,    // target height, from game manual
        0.6,     // slip factor (0=no grip, 1=perfect), tune on robot
        .0,    // launch angle degrees from horizontal
        0.001,   // sim timestep
        1500, 6500,
        25, 15.0  // RPM range, search iters, max sim time
    );
    ProjectileSimulator sim = new ProjectileSimulator(params);
    GeneratedLUT lut = sim.generateLUT();
    for (LUTEntry entry : lut.entries()) {
        if (entry.reachable()) {
            System.out.printf("%.2fm -> %.0f RPM, %.3fs TOF%n",
                entry.distanceM(), entry.rpm(), entry.tof());
        }
    }
        
        ShotCalculator.Config config = new ShotCalculator.Config();
        config.launcherOffsetX = Constants.TurretConstants.turretOffsetX;  // meters forward of robot center
        config.launcherOffsetY = Constants.TurretConstants.turretOffsety;   // meters left of center
        config.phaseDelayMs = 25;
        config.mechLatencyMs = 25;
        config.maxTiltDeg = 5;
        config.headingSpeedScalar = 1;
        config.headingReferenceDistance = 3;
    
        calc = new ShotCalculator(config);
    
        // load your shooter LUT (from ProjectileSimulator or hand-tuned)
        for (var entry : lut.entries()) {
            if (entry.reachable()) {
                calc.loadLUTEntry(entry.distanceM(), entry.rpm(), entry.tof());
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
    

    public void setTurretSpeed(double newspeed){
        turretMotor.set(newspeed);
    }

    

    private void pushToSmartDashboard() {
        SmartDashboard.putNumber("Current Flywheel Output", flywheelMotor.getAppliedOutput());
        SmartDashboard.putNumber("Flywheel Setpoint", flywheelSetpoint);
        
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
        double robotAngle = DriveTrain.getInstance().getHeading();
        double targetAngle = turretAngle - robotAngle;
        double validDegrees = validateDegrees(targetAngle);
        turretPidController.setSetpoint(validDegrees);
    }

    public void calculateShotProfile() {
        ShotCalculator.ShotInputs inputs = new ShotCalculator.ShotInputs(
        DriveTrain.getInstance().getPose(), DriveTrain.getInstance().getFieldRelativeSpeeds(), DriveTrain.getInstance().getRobotRelativeSpeeds(),
        (onBlueAlliance()? Constants.TurretConstants.hubPosBlue : Constants.TurretConstants.hubPosRed).getTranslation(),
        onBlueAlliance()? new Translation2d(-1, 0) : new Translation2d(1,0),
        0.9,
        DriveTrain.getInstance().m_gyro.getPitch(),
        DriveTrain.getInstance().m_gyro.getRoll()
    );
    ShotCalculator.LaunchParameters result = calc.calculate(inputs);
    if (result.isValid() && result.confidence() > 50) {
        setFlywheelSpeed(result.rpm());
        setFieldRelativeSetpoint(result.driveAngle().getDegrees());
    }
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
        SmartDashboard.putNumber("Turret Power", turretPower);
        setTurretSpeed(turretPower);
    }

    private boolean onBlueAlliance() {
        return RobotContainer.getCurrentAlliance() == Alliance.Blue;
    }

    @Override
    public void periodic() {
       
        pushToSmartDashboard();
       // System.out.println("Current Position: " + getTurretEncoderValue());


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
