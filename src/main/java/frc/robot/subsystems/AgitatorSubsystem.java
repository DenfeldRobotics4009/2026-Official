package frc.robot.subsystems;

import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class AgitatorSubsystem extends SubsystemBase{
    SparkFlex feederMotor;
    SparkMax agitatorMotor;
    SparkMax kickerMotor;
    
    private static AgitatorSubsystem instance;

    public static AgitatorSubsystem getInstance() {
        if (instance == null) {
          instance = new AgitatorSubsystem();
        }
        return instance;
    }

    public AgitatorSubsystem() {
        this.feederMotor = new SparkFlex(Constants.AgitatorConstants.feederID, MotorType.kBrushless);
        this.agitatorMotor = new SparkMax(Constants.AgitatorConstants.agitatorID, MotorType.kBrushless);
        this.kickerMotor = new SparkMax(Constants.AgitatorConstants.kickerID, MotorType.kBrushless);
    }

    public void setFeederSpeed(double feederSpeed){
        feederMotor.set(feederSpeed);
    }

    public void setAgitatorSpeed(double agitatorSpeed){
        agitatorMotor.set(agitatorSpeed);
    }

    public void setKickerSpeed(double kickerSpeed){
        kickerMotor.set(kickerSpeed);
    }
}
