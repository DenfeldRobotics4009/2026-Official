package frc.robot.subsystems;
import frc.robot.Configs;
import frc.robot.Constants;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class HopperSubsystem extends SubsystemBase {
    private SparkMax hopperMotor;
    private static HopperSubsystem instance;
    private SparkClosedLoopController hopperClosedLoopController;

    private double offset = 0;
    private double speed = 0.0;
    public HopperSetpoint hopperTarget;

  //  SlewRateLimiter hopperRampRate = new SlewRateLimiter(2);

    public static HopperSubsystem getInstance() {
        if(instance == null){
            instance = new HopperSubsystem();
        }
        return instance;
    }  

    public HopperSubsystem() {
        this.hopperMotor = new SparkMax(
            Constants.HopperConstants.HopperMotorID, MotorType.kBrushless);
        this.hopperClosedLoopController = hopperMotor.getClosedLoopController();
        hopperMotor.configure(Configs.Hopper.hopperConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    public double getHopperEncoderValue() {
        return hopperMotor.getAlternateEncoder().getPosition();
    }

        public double getSpeed(){
        return speed;
    }


    public void setHopperManualSpeed(double newSpeed){
        hopperMotor.set(newSpeed);
    }

    public enum HopperSetpoint {
        IN(Constants.HopperConstants.enumIntakeIN),
        OUT(Constants.HopperConstants.enumIntakeOUT);
        double hopperEncoderValue;
        HopperSetpoint(double val) {
            this.hopperEncoderValue = val;
        }
        public double getEncoderValue() {
            return hopperEncoderValue;
        }
    }


    public void setHopperTarget(HopperSetpoint var){
    // Sets our hopper target by adding offset to the current encoder value.
    hopperClosedLoopController.setSetpoint(offset+var.hopperEncoderValue, ControlType.kPosition);
    hopperTarget = var;
    }

    // public void periodic(){
    // }
}       
