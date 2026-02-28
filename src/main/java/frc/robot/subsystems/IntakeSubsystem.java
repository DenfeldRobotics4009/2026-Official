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
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;


public class IntakeSubsystem extends SubsystemBase{
    private SparkMax ArmMotor;
    private SparkClosedLoopController rotationController;

    private SparkMax ArmfollowerMotor;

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
        this.rotationController = ArmMotor.getClosedLoopController();
        ArmMotor.configure(Configs.Intake.intakeConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        this.ArmfollowerMotor = new SparkMax(
            Constants.IntakeConstants.ArmFollowerMotorID,
            MotorType.kBrushless
        );
        ArmfollowerMotor.configure(Configs.Intake.intakeFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        // Make sure the follower is following the intake rotation motor ID, its inverted from the rotation motor
        // if(!(ArmfollowerMotor.isFollower() 
        // && ArmfollowerMotor.configAccessor.getFollowerModeLeaderId() == Constants.IntakeConstants.ArmMotorID
        // && ArmfollowerMotor.configAccessor.getFollowerModeInverted() 
        // && ArmfollowerMotor.configAccessor.getInverted())){
        //     ERROR = true;
        // }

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

    // Controls the rotation of the intake
    public void setIntakePositionSpeed(double speed){
        ArmMotor.set(speed);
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
        System.out.println("Arm: " + ArmMotor.getAppliedOutput() + " Armfollower: " + ArmfollowerMotor.getAppliedOutput());
    }

}