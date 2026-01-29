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

public class Climber extends SubsystemBase {
    private SparkMax climberMotor;
    private static Climber instance;
    private SparkClosedLoopController climberClosedLoopController;

    private double offset = 0;

    SlewRateLimiter climberRampRate = new SlewRateLimiter(2);

    public static Climber getInstance() {
        if(instance == null){
            instance = new Climber();
        }
        return instance;
    }  

    public Climber() {
        this.climberMotor = new SparkMax(
            Constants.ClimberConstants.ClimberMotorID, MotorType.kBrushless);
        this.climberClosedLoopController = climberMotor.getClosedLoopController();
        climberMotor.configure(Configs.Climber.climberConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    public double getclimberEncoderValue() {
        return climberMotor.getEncoder().getPosition();
    }

    public enum climberSetpoint {
        DOWN(Constants.ClimberConstants.enumClimberDOWN),
        UP(Constants.ClimberConstants.enumClimberUP);
        double climberEncoderValue;
        climberSetpoint(double val) {
            this.climberEncoderValue = val;
        }
        public double getEncoderValue() {
            return climberEncoderValue;
        }
    }

    public static climberSetpoint climberTarget;
    public void setclimberTarget(climberSetpoint var){
    // Sets our climber target by adding offset to the current encoder value.
    climberClosedLoopController.setSetpoint(offset+var.climberEncoderValue, ControlType.kPosition);
    climberTarget = var;
    }

    // public void periodic(){
    // }
}       
