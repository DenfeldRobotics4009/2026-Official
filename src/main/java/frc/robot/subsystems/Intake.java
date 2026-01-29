package frc.robot.subsystems;

import java.nio.file.attribute.PosixFileAttributeView;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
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


public class Intake extends SubsystemBase{
    private SparkMax rotationMotor;
    private SparkClosedLoopController rotationController; 

    private SparkMax intakeMotor;

    private static Intake instance;

    public static Intake getInstance() {
        if (instance == null) {
          instance = new Intake();
        }
        return instance;
    }

    /**
     * Creates an Intake subsystem.
     */
    public Intake(){
        this.rotationMotor = new SparkMax(
            Constants.IntakeConstants.IntakeRotationMotorID, 
            MotorType.kBrushless
        );
        this.rotationController = rotationMotor.getClosedLoopController();
        rotationMotor.configure(Configs.Intake.intakeConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        this.intakeMotor = new SparkMax(
            Constants.IntakeConstants.IntakeMotorID, 
            MotorType.kBrushless
        );

    }

    public void setIntakeSpeed(double speed){
        intakeMotor.set(speed);
    }

    public double getRotationMotorEncoder() {
        return rotationMotor.getAbsoluteEncoder().getPosition();
    }

    public double getRotationMotorAbsoluteEncoderValue(){
        return rotationMotor.getAbsoluteEncoder().getPosition();
    }

    // Controls the rotation of the intake
    public void setIntakeRotationSpeed(double speed){
        rotationController.setSetpoint(getRotationMotorAbsoluteEncoderValue(), ControlType.kPosition);
    }

    private IntakeAngle target = IntakeAngle.UP;
    public void setIntakeTarget(IntakeAngle var){
        //sets the manipulator's target angle using an encoder and a setpoint
        target  = var;
    }

    public IntakeAngle intakeTarget;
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

    // @Override
    // public void periodic() { 
    // }

}