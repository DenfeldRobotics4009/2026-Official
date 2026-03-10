package frc.robot.subsystems;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import frc.robot.Configs;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Configs.Intake;


public class IntakeSubsystem extends SubsystemBase{
    private SparkMax ArmMotor;
    private SparkMax ArmfollowerMotor;

    private PIDController armPidController;
    private PIDController correctionPidController;

    private SparkMax FuelIntakingMotor;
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
        this.ArmMotor = new SparkMax(
            Constants.IntakeConstants.ArmMotorID, 
            MotorType.kBrushless
        );
        this.armPidController = new PIDController(0.25, 0, 0.027);
        ArmMotor.configure(Configs.Intake.armConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        armPidController.enableContinuousInput(0, 2*Math.PI);
        // armPidController.setSetpoint(1.44);
        // armPidController.setSetpoint(0.12);
        intakeTarget = IntakeAngle.UP;
        armPidController.setSetpoint(IntakeAngle.UP.getEncoderValue());
        

        this.ArmfollowerMotor = new SparkMax(
            Constants.IntakeConstants.ArmFollowerMotorID,
            MotorType.kBrushless
        );
        this.correctionPidController = new PIDController(0.2, 0, 0);
        correctionPidController.enableContinuousInput(0, 2*Math.PI);
        ArmfollowerMotor.configure(Configs.Intake.armFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);


        this.FuelIntakingMotor = new SparkMax(
            Constants.IntakeConstants.FuelIntakingMotorID, 
            MotorType.kBrushless
        );

    }

    public void setIntakeSpeed(double speed){
        FuelIntakingMotor.set(speed);
    }

    public AbsoluteEncoder getArmMotorEncoder() {
        return ArmMotor.getAbsoluteEncoder();
    }

    public double getArmMotorAbsoluteEncoderValue(){
        return ArmMotor.getAbsoluteEncoder().getPosition();
    }
    public double getArmFollowerAbsoluteEncoderValue(){
        return ArmfollowerMotor.getAbsoluteEncoder().getPosition();
    }

    public double getArmMotorAppliedOutput() {
        return ArmMotor.getAppliedOutput();
    }
    public double getArmFollowerMotorAppliedOutput() {
        return ArmfollowerMotor.getAppliedOutput();
    }

  
    public IntakeAngle getIntakeTarget(){
        return intakeTarget;
    }

    public enum IntakeAngle{
        DOWN(Constants.IntakeConstants.enumIntakeDOWN),
        UP(Constants.IntakeConstants.enumIntakeUP),
        MIDDLE(Constants.IntakeConstants.enumIntakeMiddle);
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
        armPidController.setSetpoint(offset+var.getEncoderValue());
        intakeTarget = var;
    }

    // Controls the rotation of the intake, it also slimes out Owen
    public void setIntakePositionSpeed(){

        double armPower = armPidController.calculate(getArmMotorAbsoluteEncoderValue());
        // double armPower = 0;

        double feedForward = Constants.IntakeConstants.armkF * Math.sin(getArmMotorAbsoluteEncoderValue()-.45);
        double armOutputPower = armPower - feedForward;

        // Stop arm motor if outside of range
        if (getArmMotorAbsoluteEncoderValue() > 5 && armOutputPower < 0) {
            ArmMotor.set(0);
            
        // Don't drive arm motor the wrong way to get to down setpoint
        } else if (getArmMotorAbsoluteEncoderValue() > IntakeAngle.DOWN.getEncoderValue() && getArmMotorAbsoluteEncoderValue() < 5 && armOutputPower > 0) {
            ArmMotor.set(0);
       
        // If arm and follower motors are off by too much and both encoders are within range,
        // only run feedforward to arm motor to correct offset
        } else if (Math.abs(getArmFollowerAbsoluteEncoderValue() - getArmMotorAbsoluteEncoderValue()) > Constants.IntakeConstants.armOffsetTolerance 
        && (getArmMotorAbsoluteEncoderValue() > 0 && getArmMotorAbsoluteEncoderValue() < 5) 
        && (getArmFollowerAbsoluteEncoderValue() > 0 && getArmFollowerAbsoluteEncoderValue() < 5)) {
            ArmMotor.set(-feedForward);
            
        // If arm is in deadzone, set speed to 0
        } else if (
        (intakeTarget == IntakeAngle.UP && (getArmMotorAbsoluteEncoderValue() < Constants.IntakeConstants.deadzoneUP || getArmMotorAbsoluteEncoderValue() > 5 )) ||
        (intakeTarget == IntakeAngle.DOWN && (getArmMotorAbsoluteEncoderValue() > Constants.IntakeConstants.deadzoneDOWN) && getArmMotorAbsoluteEncoderValue() < 5))  {
            ArmMotor.set(0);
           
        // Power arm with pid
        } else {
            ArmMotor.set(armOutputPower);
        }

        double correctionPower = correctionPidController.calculate(getArmFollowerAbsoluteEncoderValue(), getArmMotorAbsoluteEncoderValue());
        double followerOutputPower = armPower - feedForward + correctionPower;
        
        // Stop follower motor if outside of range
        if (getArmFollowerAbsoluteEncoderValue() > 5 && followerOutputPower < 0) {
            ArmfollowerMotor.set(0);

        // Don't drive follower motor the wrong way to get to down setpoint
        } else if (getArmFollowerAbsoluteEncoderValue() > IntakeAngle.DOWN.getEncoderValue() && getArmFollowerAbsoluteEncoderValue() < 5 && followerOutputPower > 0) {
            ArmfollowerMotor.set(0);

        // If arm and follower motors are off by too much and both encoders are within range,
        // only run feedforward and correctional power to follower motor to correct offset
        } else if (Math.abs(getArmFollowerAbsoluteEncoderValue() - getArmMotorAbsoluteEncoderValue()) > Constants.IntakeConstants.armOffsetTolerance 
        && (getArmMotorAbsoluteEncoderValue() > 0 && getArmMotorAbsoluteEncoderValue() < 5) 
        && (getArmFollowerAbsoluteEncoderValue() > 0 && getArmFollowerAbsoluteEncoderValue() < 5)) {
            ArmfollowerMotor.set(-feedForward + correctionPower);

        // If follwer is in deadzone, set speed to 0
        } else if ((intakeTarget == IntakeAngle.UP &&
        (getArmFollowerAbsoluteEncoderValue() < 0.05 || getArmFollowerAbsoluteEncoderValue() > 5 )) ||
        (intakeTarget == IntakeAngle.DOWN && (getArmFollowerAbsoluteEncoderValue() > 1.44) && getArmFollowerAbsoluteEncoderValue() < 5)) {
            ArmfollowerMotor.set(0);

        // Power follower motor with pid
        } else {
            ArmfollowerMotor.set(followerOutputPower);
        }

    }

    // @Override
    public void periodic() { 
        SmartDashboard.putNumber("Arm Motor Encoder Value", getArmMotorAbsoluteEncoderValue());
        SmartDashboard.putNumber("Follower Motor Encoder Value", getArmFollowerAbsoluteEncoderValue());
        SmartDashboard.putString("Intake Position", armPidController.getSetpoint()==Constants.IntakeConstants.enumIntakeDOWN? "down":"up");
        setIntakePositionSpeed();

        // System.out.println("Arm: " + ArmMotor.getAppliedOutput() + " Armfollower: " + ArmfollowerMotor.getAppliedOutput());
    }

}