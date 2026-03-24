// package frc.robot.subsystems;
// import frc.robot.Configs;
// import frc.robot.Constants;

// import com.revrobotics.PersistMode;
// import com.revrobotics.ResetMode;
// import com.revrobotics.spark.SparkClosedLoopController;
// import com.revrobotics.spark.SparkMax;
// import com.revrobotics.spark.SparkBase.ControlType;
// import com.revrobotics.spark.SparkLowLevel.MotorType;
// import edu.wpi.first.math.filter.SlewRateLimiter;
// import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
// import edu.wpi.first.wpilibj2.command.SubsystemBase;

// public class ClimberSubsystem extends SubsystemBase {
//     private SparkMax climberMotor;
//     private static ClimberSubsystem instance;
//     private SparkClosedLoopController climberClosedLoopController;

//     private double offset = 0;
//     public ClimberSetpoint climberTarget;

//     public static ClimberSubsystem getInstance() {
//         if(instance == null){
//             instance = new ClimberSubsystem();
//         }
//         return instance;
//     }  

//     public ClimberSubsystem() {
//         this.climberMotor = new SparkMax(
//             Constants.ClimberConstants.ClimberMotorID, MotorType.kBrushless);
//         // this.climberClosedLoopController = climberMotor.getClosedLoopController();
//         climberMotor.configure(Configs.Climber.climberConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
//     }

//     public void setClimberSpeed(double speed) {
//         climberMotor.set(speed);
//     }

//     public double getclimberEncoderValue() {
//         return climberMotor.getEncoder().getPosition();
//     }

//     public enum ClimberSetpoint {
//         DOWN(Constants.ClimberConstants.enumClimberDOWN),
//         UP(Constants.ClimberConstants.enumClimberUP);
//         double climberEncoderValue;
//         ClimberSetpoint(double val) {
//             this.climberEncoderValue = val;
//         }
//         public double getEncoderValue() {
//             return climberEncoderValue;
//         }
//     }


//     public void setClimberTarget(ClimberSetpoint var){
//     // Sets our climber target by adding offset to the current encoder value.
//     climberClosedLoopController.setSetpoint(offset+var.climberEncoderValue, ControlType.kPosition);
//     climberTarget = var;
//     }

//     public void periodic(){
//         SmartDashboard.putNumber("Climber Power", climberMotor.getAppliedOutput());
//     }
// }       
