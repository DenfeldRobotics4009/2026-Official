package frc.robot.subsystems;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.AbsoluteEncoderConfig;
import com.revrobotics.spark.config.EncoderConfig;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.commands.turretShooterCommand;

public class TurretSubsystem extends SubsystemBase{
     private SparkFlex flywheelMotor;
     private SparkFlex turretMotor;
     private static TurretSubsystem instance;

    public static  TurretSubsystem getInstance() {
        if (instance == null) {
          instance = new TurretSubsystem();
        }
        return instance;
    }

    private double speed = 0.0;
    private double exitVelocity = 9;
    private double hypotenuseDistance = 5.6;

    private PIDController flywheelPID = new PIDController(1.07, 0, 0.02);
 
    private Pose2d hubLocation;
    private double xDistance = 1;
    private double yDistance = 1;

    public TurretSubsystem() {
        SmartDashboard.putNumber("xDistance", hypotenuseDistance);
                this.flywheelMotor = new SparkFlex(
            Constants.TurretConstants.turretFlywheelID, MotorType.kBrushless);

                this.turretMotor = new SparkFlex(
            Constants.TurretConstants.turretID, MotorType.kBrushless);
    }
   
    public double getSpeed(){
        return speed;
    }

    public void setFlywheelSpeed(double newSpeed){
        speed = newSpeed;
    }

    public void setTurretSpeed(double newspeed){
        if (turretMotor.getEncoder().getPosition() < 2 && turretMotor.getEncoder().getPosition() < 2) {
            speed = newspeed;
        }
    }

    @Override
        public void periodic() {
        double currentOutput = flywheelMotor.getAppliedOutput();
        SmartDashboard.putNumber("Output", currentOutput);
                hypotenuseDistance = SmartDashboard.getNumber("hypotenuseDistance", hypotenuseDistance);
        SmartDashboard.putNumber("YAngle", getYAngle());
        SmartDashboard.putNumber("eVel", exitVelocity);
        SmartDashboard.putNumber("XAngle", getXAngle());
        changePower();
        calculateHypotenuse();
        getHubLocation();

        double currentVelocity = flywheelMotor.getEncoder().getVelocity();
        SmartDashboard.putNumber("Flywheel Speed", currentVelocity);
        SmartDashboard.putNumber("Target RPM", 5088);
        flywheelMotor.set(flywheelPID.calculate(speed));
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
        double yDisSqr = Math.pow(xDistance,2);
        hypotenuseDistance = Math.sqrt(xDisSqr+yDisSqr);
    }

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
