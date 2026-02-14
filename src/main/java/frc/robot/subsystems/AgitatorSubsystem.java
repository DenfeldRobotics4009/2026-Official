package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;
import frc.robot.Constants;

public class AgitatorSubsystem extends SubsystemBase{
    SparkFlex feederMotor;
    SparkMax agitatorMotor;
    SparkMax kickerMotor;

    private SparkClosedLoopController feederClosedLoopController;
    private SparkClosedLoopController kickerClosedLoopController;
    
    private static AgitatorSubsystem instance;

    public static AgitatorSubsystem getInstance() {
        if (instance == null) {
          instance = new AgitatorSubsystem();
        }
        return instance;
    }

    public AgitatorSubsystem() {
        this.feederMotor = new SparkFlex(Constants.AgitatorConstants.feederID, MotorType.kBrushless);
        this.feederClosedLoopController = feederMotor.getClosedLoopController();
        feederMotor.configure(Configs.Agitator.feederConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        this.agitatorMotor = new SparkMax(Constants.AgitatorConstants.agitatorID, MotorType.kBrushless);

        this.kickerMotor = new SparkMax(Constants.AgitatorConstants.kickerID, MotorType.kBrushless);
        this.kickerClosedLoopController = kickerMotor.getClosedLoopController();
        kickerMotor.configure(Configs.Agitator.kickerConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    public void setFeederSpeed(double feederSpeed){
        feederClosedLoopController.setSetpoint(feederSpeed, ControlType.kVelocity);
    }

    public void setAgitatorSpeed(double agitatorSpeed){
        agitatorMotor.set(agitatorSpeed);
    }

    public void setKickerSpeed(double kickerSpeed){
        kickerClosedLoopController.setSetpoint(kickerSpeed, ControlType.kVelocity);
    }
}
