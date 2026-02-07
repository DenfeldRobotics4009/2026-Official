package frc.robot.subsystems;

import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class AgitatorSubsystem extends SubsystemBase{
    SparkFlex feederMotor;
    SparkMax agitatorMotor;
    private double feederspeed = 0.0;
    private double agitatorspeed = 0.0;
    private static AgitatorSubsystem instance;

        public static AgitatorSubsystem getInstance() {
        if (instance == null) {
          instance = new AgitatorSubsystem();
        }
        return instance;
    }

public AgitatorSubsystem() {
    this.feederMotor = new SparkFlex(
        Constants.AgitatorConstants.feederID, MotorType.kBrushless
        );
        this.agitatorMotor = new SparkMax(Constants.AgitatorConstants.agitatorID, MotorType.kBrushless);
    }

    public double getFeederSpeed() {
        return feederspeed;
    }

    public void setFeederSpeed(double newspeed){
        feederspeed = newspeed;
    }
        public double getAgitatorSpeed() {
        return agitatorspeed;
    }

    public void setAgitatorSpeed(double newspeed){
        agitatorspeed = newspeed;
    }
}
