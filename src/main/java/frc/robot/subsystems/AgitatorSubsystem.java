package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;
import frc.robot.Constants;

public class AgitatorSubsystem extends SubsystemBase{
    SparkFlex kickerMotor;
    SparkMax agitatorMotor;
    SparkMax assistorMotor;

    private SparkClosedLoopController kickerClosedLoopController;
    
    private static AgitatorSubsystem instance;

    public static AgitatorSubsystem getInstance() {
        if (instance == null) {
          instance = new AgitatorSubsystem();
        }
        return instance;
    }

    public AgitatorSubsystem() {
        this.kickerMotor = new SparkFlex(Constants.AgitatorConstants.kickerID, MotorType.kBrushless);
        this.kickerClosedLoopController = kickerMotor.getClosedLoopController();
        kickerMotor.configure(Configs.Agitator.kickerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        this.agitatorMotor = new SparkMax(Constants.AgitatorConstants.agitatorID, MotorType.kBrushless);

        this.assistorMotor = new SparkMax(Constants.AgitatorConstants.assistorID, MotorType.kBrushless);
    }

    public void setKickerSpeed(double kickerSpeed){
        kickerClosedLoopController.setSetpoint(kickerSpeed, ControlType.kMAXMotionVelocityControl);
    }

    public void setAgitatorSpeed(double agitatorSpeed){
        if ((TurretSubsystem.getInstance().getFlywheelSpeed() > TurretSubsystem.getInstance().flywheelClosedLoopController.getSetpoint() - 500 
        && TurretSubsystem.getInstance().flywheelClosedLoopController.getSetpoint() > 0) || agitatorSpeed == 0) {
            agitatorMotor.set(agitatorSpeed);
        }
    }

    public void setAssistorSpeed(double assistorSpeed){
        if ((TurretSubsystem.getInstance().getFlywheelSpeed() > TurretSubsystem.getInstance().flywheelClosedLoopController.getSetpoint() - 500
         && TurretSubsystem.getInstance().flywheelClosedLoopController.getSetpoint() > 0) || assistorSpeed == 0) {
            assistorMotor.set(assistorSpeed);
        }
    }

    public void periodic() {
        SmartDashboard.putNumber("Kicker Speed", kickerMotor.getEncoder().getVelocity());
    }
}
