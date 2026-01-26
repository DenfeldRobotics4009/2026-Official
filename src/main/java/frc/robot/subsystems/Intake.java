package frc.robot.subsystems;

import java.nio.file.attribute.PosixFileAttributeView;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;


public class Intake extends SubsystemBase{
    private SparkMax rotationMotor;
    private SparkMax intakeMotor;
    private PIDController manipulatorpid;
    public PIDController getManipulatorPid() {
        return manipulatorpid;
    }
    
    private static Intake instance;

    public static  Intake getInstance() {
        if (instance == null) {
          instance = new Intake();
        }
        return instance;
    }
    public double getRotationMotorAbsoluteEncoderValue(){
        return rotationMotor.getAbsoluteEncoder().getPosition();
    }
    /**
     * Creates an algae manipulator subsystem.
     */
    public Intake(){
        this.rotationMotor = new SparkMax(
            Constants.IntakeConstants.IntakeRotationMotorID, 
            MotorType.kBrushless
        );
        this.intakeMotor = new SparkMax(
            Constants.IntakeConstants.IntakeMotorID, 
            MotorType.kBrushless
        );
        manipulatorpid = new PIDController(
            Constants.IntakeConstants.Intakep, //TODO: Tune PID
            Constants.IntakeConstants.Intakei, 
            Constants.IntakeConstants.Intaked
        );
        manipulatorpid.enableContinuousInput(0, 2* Math.PI);
        manipulatorpid.setTolerance(0.06);
    }

    public void setIntakeSpeed(double speed){
        intakeMotor.set(speed);
    }
    public double getRotationMotorEncoder() {
        return rotationMotor.getAbsoluteEncoder().getPosition();
    }

    public void setIntakeRotationSpeed(double speed){

        double feedforward = Constants.IntakeConstants.pF * Math.sin(getRotationMotorEncoder()-.25);
        if(manipulatorpid.atSetpoint()){
            feedforward = 0;
        }
        rotationMotor.set(speed - feedforward);
    }
    public void setRotationMotorSpeed(double speed){
        rotationMotor.set(speed);
    }
    private ManipulatorAngle target = ManipulatorAngle.UP;
    public void setManipulatorTarget(ManipulatorAngle var){
        //sets the manipulator's target angle using an encoder and a setpoint
        target  = var;
    }

    public ManipulatorAngle manipulatorTarget;
    public ManipulatorAngle getManipulatorTarget(){
        return manipulatorTarget;
    }

    public enum ManipulatorAngle{
        DOWN(Constants.IntakeConstants.enumIntakeDOWN),
        UP(Constants.IntakeConstants.enumIntakeUP);
        double manipulatorEncoderValue;
        ManipulatorAngle(double val){
            this.manipulatorEncoderValue = val;
        }
        public double getEncoderValue(){
            return manipulatorEncoderValue;
        }
    }

    @Override
    public void periodic() {
        // TODO Auto-generated method stub
        double wristSpeed = manipulatorpid.calculate(getRotationMotorAbsoluteEncoderValue(),target.manipulatorEncoderValue);
        setRotationMotorSpeed(wristSpeed);
        // if(target == ManipulatorAngle.UP && !manipulatorpid.atSetpoint()){
        //     setL1ManipulatorManipulatorSpeed(-0.06);
        // }
    }

}