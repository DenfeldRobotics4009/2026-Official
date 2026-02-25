package frc.robot.subsystems;

import java.nio.file.attribute.PosixFileAttributeView;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.ClosedLoopConfig;
import frc.robot.Configs;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;


public class IntakeSubsystem extends SubsystemBase{
    private SparkMax rotationMotor;
    private SparkClosedLoopController rotationController;

    private SparkMax followerMotor;

    private SparkMax intakeMotor;
    public IntakeAngle intakeTarget;
    private static IntakeSubsystem instance;

    private double offset = 0;

        boolean ERROR = false;

    public static IntakeSubsystem getInstance() {
        if (instance == null) {
          instance = new IntakeSubsystem();
        }
        return instance;
    }

    /**
     * Creates an Intake subsystem.
     */
    public IntakeSubsystem(){
        this.rotationMotor = new SparkMax(
            Constants.IntakeConstants.IntakeRotationMotorID, 
            MotorType.kBrushless
        );
        this.rotationController = rotationMotor.getClosedLoopController();
        rotationMotor.configure(Configs.Intake.intakeConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        this.followerMotor = new SparkMax(
            Constants.IntakeConstants.IntakeFollowerMotorID,
            MotorType.kBrushless
        );
        followerMotor.configure(Configs.Intake.intakeFollowerConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        // Make sure the follower is following the intake rotation motor ID, its inverted from the rotation motor
        if(!(followerMotor.isFollower() 
        && followerMotor.configAccessor.getFollowerModeLeaderId() == Constants.IntakeConstants.IntakeRotationMotorID
        && followerMotor.configAccessor.getFollowerModeInverted() 
        && followerMotor.configAccessor.getInverted())){
            ERROR = true;
        }

        this.intakeMotor = new SparkMax(
            Constants.IntakeConstants.IntakeMotorID, 
            MotorType.kBrushless
        );

    }

    public void setIntakeSpeed(double speed){
        intakeMotor.set(speed);
    }

    public RelativeEncoder getRotationMotorEncoder() {
        return rotationMotor.getAlternateEncoder();
    }

    public double getRotationMotorAlternateEncoderValue(){
        return rotationMotor.getAlternateEncoder().getPosition();
    }

    // Controls the rotation of the intake
    public void setIntakePositionSpeed(double speed){
        rotationController.setSetpoint(speed, ControlType.kVelocity);
    }

  
    public IntakeAngle getIntakeTarget(){
        return intakeTarget;
    }

    public enum IntakeAngle{
        DOWN(Constants.IntakeConstants.enumIntakeDOWN),
        UP(Constants.IntakeConstants.enumIntakeUP);
        double manipulatorEncoderValue;
        IntakeAngle(double val){
            this.manipulatorEncoderValue = val;
        }
        public double getEncoderValue(){
            return manipulatorEncoderValue;
        }
    }

    public void setIntakeTarget(IntakeAngle var){
        //sets the manipulator's target angle using an encoder and a setpoint
        rotationController.setSetpoint(offset+var.manipulatorEncoderValue, ControlType.kPosition);
        intakeTarget = var;
    }

    // @Override
    public void periodic() { 
        // System.out.println(getRotationMotorAlternateEncoderValue());
    }

}