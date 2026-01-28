package frc.robot.subsystems;
import frc.robot.Constants;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Hopper extends SubsystemBase {
    private SparkMax hopperMotor;
    private PIDController hopperpid;
    private static Hopper instance;
    private static Hopper getInstance() {
        if(instance==null){
            instance= new Hopper();
     
        } return instance;

    }  
    public Hopper(){
        this.hopperMotor=new SparkMax(
            Constants.HopperConstants.HopperRotationMotorID, MotorType.kBrushless);
            hopperpid=new PIDController(0, 0, 0);
    }
    public void setHopperSpeed(double speed){
        hopperMotor.set(speed);
    }
    public void periodic(){
        double hopperSpeed = hopperpid.calculate(0);
        setHopperSpeed(0);
    }
}       
