package frc.robot.subsystems;

import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.Constants.TurretConstants;

public class TurretSubsystem extends SubsystemBase{
    private SparkFlex flywheelMotor;
    public final SparkClosedLoopController flywheelClosedLoopController;


    private SparkMax turretMotor;
    public final SparkClosedLoopController turretMotorClosedLoopController;

    private static TurretSubsystem instance;

    private PhotonCamera aimCamera = new PhotonCamera("AimCamera");
    

    public static  TurretSubsystem getInstance() {
        if (instance == null) {
          instance = new TurretSubsystem();
        }
        return instance;
    }

    private double flywheelSetpoint = 0.0;
    private double turretSpeed = 0.0;
    private double exitVelocity = 9;
    private double hypotenuseDistance = 5.6;

    private Pose2d hubLocation;
    private double xDistance = 1;
    private double yDistance = 1;

    public TurretSubsystem() {
        SmartDashboard.putNumber("xDistance", hypotenuseDistance);

        this.flywheelMotor = new SparkFlex(
            Constants.TurretConstants.turretFlywheelID, MotorType.kBrushless);
        this.flywheelClosedLoopController = flywheelMotor.getClosedLoopController();
        
        flywheelMotor.configure(Configs.Turret.shooterFlywheelConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        

        this.turretMotor = new SparkMax(
            Constants.TurretConstants.turretID, MotorType.kBrushless);
        this.turretMotorClosedLoopController = turretMotor.getClosedLoopController();
        turretMotor.configure(Configs.Turret.turretRotationConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        turretMotor.getAlternateEncoder().setPosition(Constants.TurretConstants.startAngle);
        
    }


    // get angle from turret camera to best target april tag
    public double getDesiredTurretAngle() {
        PhotonPipelineResult aimCameraResult = aimCamera.getLatestResult();
        if (aimCameraResult.hasTargets()) {
            return aimCameraResult.getBestTarget().getBestCameraToTarget().getRotation().getAngle();
        } else {
            return 0;
        }
    }


    // get id of best target
    public int getBestTargetTagID () {
        PhotonPipelineResult aimCameraResult = aimCamera.getLatestResult();
        if (aimCameraResult.hasTargets()) {
            // System.out.println(aimCameraResult.getBestTarget().getFiducialId());
            return aimCameraResult.getBestTarget().getFiducialId();
        } else {
            // System.out.println("No targets");
            return 0;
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

    // ensure our setpoint is within our degrees of rotation
    public double validateDegrees(double desiredrotation) {
        while(desiredrotation > TurretConstants.maxTurretAngleDegrees
         || desiredrotation < TurretConstants.minTurretAngleDegrees) {
            if(desiredrotation > TurretConstants.maxTurretAngleDegrees && desiredrotation < TurretConstants.maxTurretAngleDegrees + TurretConstants.turretDeadzone) {
                return TurretConstants.maxTurretAngleDegrees;
            }
            if (desiredrotation > TurretConstants.maxTurretAngleDegrees) {
                desiredrotation = desiredrotation - 360;
            } else if(desiredrotation < TurretConstants.minTurretAngleDegrees) {
                desiredrotation = desiredrotation + 360;
            }
        }
        return desiredrotation;
    }

    public void setTurretOdometryRelativeSetpoint(double setpoint, double robotAnglularVelocity) {
        double setSetpoint = setpoint;
        double validDegrees = validateDegrees(setSetpoint);
        
        // turretMotorClosedLoopController.setSetpoint(validDegrees, ControlType.kPosition);// ClosedLoopSlot.kSlot0, Constants.TurretConstants.rotationalFeedforwards * robotAnglularVelocity, ArbFFUnits.kPercentOut);
        SmartDashboard.putNumber("Turret Target", validDegrees + DriveTrain.getInstance().getHeading());
       // System.out.println("Setpoint: " + validDegrees);
    }

    public void setTurretTurretRelativeSetpoint(double setpoint) {
        double robotAngle = DriveTrain.getInstance().getHeading();
        double setSetpoint = setpoint + robotAngle;
        double validDegrees = validateDegrees(setSetpoint);
        turretMotorClosedLoopController.setSetpoint(validDegrees, ControlType.kPosition);
    }

    Translation2d id10Offset = new Translation2d(2/3, 0);

    // only use hub tags
    public Transform2d getTurretToTargetTransform3d() {
        PhotonPipelineResult aimCameraResult = aimCamera.getLatestResult();
    if (aimCameraResult.hasTargets() && aimCameraResult.getBestTarget().getFiducialId() == 10) {

        Transform3d targetTransform3d = aimCameraResult.getBestTarget().getBestCameraToTarget(); 
        //angle targetTransform3d.getRotation().toRotation2d()
        double adjacent = targetTransform3d.getRotation().toRotation2d().getCos() * id10Offset.getX();
        double opposite = targetTransform3d.getRotation().toRotation2d().getSin() * id10Offset.getX();

        return new Transform2d(targetTransform3d.getX() + adjacent,
            targetTransform3d.getY() + opposite,
            targetTransform3d.getRotation().toRotation2d());

        
    } else {
        return null;
    }
    }

    @Override
        public void periodic() {
        double currentFlywheelOutput = flywheelMotor.getAppliedOutput();
        SmartDashboard.putNumber("Current Flywheel Output", currentFlywheelOutput);
                hypotenuseDistance = SmartDashboard.getNumber("hypotenuseDistance", hypotenuseDistance);
        SmartDashboard.putNumber("YAngle", getYAngle());
        SmartDashboard.putNumber("eVel", exitVelocity);
        SmartDashboard.putNumber("XAngle", getXAngle());
        changePower();
        calculateHypotenuse();
        getHubLocation();

        double currentVelocity = flywheelMotor.getEncoder().getVelocity();
        double flywheelSetpoint = 0;
        SmartDashboard.putNumber("Flywheel Setpoint", flywheelSetpoint);
        SmartDashboard.putNumber("Flywheel Speed", currentVelocity);

        SmartDashboard.putNumber("Target Flywheel Speed", Constants.TurretConstants.flywheelTargetSpeed);
        SmartDashboard.putNumber("Turret Encoder value", getTurretEncoderValue());
       // System.out.println("Current Position: " + getTurretEncoderValue());
    }


    private double getYAngle() {
        final double gxsqr = Constants.TurretConstants.gravity * Math.pow(hypotenuseDistance, 2);
        final double yvsqr = 2 * Constants.TurretConstants.yPos * Math.pow(exitVelocity, 2);
        final double insidesqrt = Math.sqrt(Math.pow(exitVelocity, 4) - Constants.TurretConstants.gravity*(gxsqr+yvsqr));
        final double topOfFraction = Math.pow(exitVelocity, 2) + insidesqrt;
        final double bottomOfFraction = Constants.TurretConstants.gravity * hypotenuseDistance;
        final double insideArcTan = topOfFraction / bottomOfFraction;
        // math is hard

        return Math.toDegrees(Math.atan(insideArcTan));
    }

    private void changePower() {
        if (hypotenuseDistance >= 4.5) {
            exitVelocity = 9;
        } else if (hypotenuseDistance >= 2.75) {
            exitVelocity = 8.1;
        } else if (hypotenuseDistance >= 2) {
            exitVelocity = 7.2;
        } else {
            exitVelocity = 6.75;
        }
    }

    private double getXAngle() {
        return Math.atan(xDistance/yDistance);
    }

    private void calculateHypotenuse() {
        double xDisSqr = Math.pow(xDistance,2);
        double yDisSqr = Math.pow(yDistance,2);
        hypotenuseDistance = Math.sqrt(xDisSqr+yDisSqr);
    }

    // TODO: remove herobrine

    private void getHubLocation() {
        if (RobotContainer.currentAlliance == Alliance.Red) {
            hubLocation = Constants.TurretConstants.hubPosRed;

        } else if (RobotContainer.currentAlliance == Alliance.Blue) {
            hubLocation = Constants.TurretConstants.hubPosBlue;
        } else {
            System.err.println("No alliance");
        }
    }

}
