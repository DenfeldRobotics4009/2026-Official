package frc.robot;

import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.AbsoluteEncoderConfig;
import com.revrobotics.spark.config.AlternateEncoderConfig;
import com.revrobotics.spark.config.EncoderConfig;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.AlternateEncoderConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import frc.robot.Constants.ModuleConstants;

public final class Configs {
        public static final class Turret {
                public static final SparkFlexConfig shooterFlywheelConfig = new SparkFlexConfig();
                public static final SparkMaxConfig turretRotationConfig = new SparkMaxConfig();
                static {
                        // Flywheel configs
                        shooterFlywheelConfig.closedLoop
                        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                        .pid(0.0005, 0, 0.00001)
                        .feedForward
                                .kV(0.00185);
                                // Set MAXMotion parameters
                        shooterFlywheelConfig.closedLoop.maxMotion
                                .cruiseVelocity(6784)
                                .maxAcceleration(5000)
                                .allowedProfileError(10);
                                
                        shooterFlywheelConfig.inverted(true);
                        shooterFlywheelConfig.encoder.velocityConversionFactor(1);
                        shooterFlywheelConfig.encoder.positionConversionFactor(1);
                       

                        // Turret configs
                        turretRotationConfig.closedLoop
                        //Delete .feedbacksensor if not using absolute encoder
                                .feedbackSensor(FeedbackSensor.kAlternateOrExternalEncoder)
                                .pid(0.025, 0, 0.00015);
                        turretRotationConfig.inverted(false);
                        turretRotationConfig.alternateEncoder
                                .countsPerRevolution(8192)
                                .inverted(false)
                                .positionConversionFactor(360 / 10) // degrees
                                .velocityConversionFactor((360 / 10) / 60.0) // degrees per second
                                // This applies to REV Through Bore Encoder V2 (use REV_ThroughBoreEncoder for V1):
                                .apply(AlternateEncoderConfig.Presets.REV_ThroughBoreEncoder);
                }
        }
        public static final class Agitator {
                public static final SparkMaxConfig feederConfig = new SparkMaxConfig();
                public static final SparkMaxConfig kickerConfig = new SparkMaxConfig();
                
                static {
                        //TODO: slime out owen
                        feederConfig.closedLoop
                                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                                .pid(0.1, 0, 0); 
                        feederConfig.inverted(false);
                        kickerConfig.closedLoop
                                .pid(0.1, 0, 0);
                }
        }
        public static final class MAXSwerveModule {
                public static final SparkMaxConfig drivingConfig = new SparkMaxConfig();
                public static final SparkMaxConfig turningConfig = new SparkMaxConfig();

                static {
                        // Use module constants to calculate conversion factors and feed forward gain.
                        double drivingFactor = ModuleConstants.kWheelDiameterMeters * Math.PI
                                / ModuleConstants.kDrivingMotorReduction;
                        double turningFactor = 2 * Math.PI;
                        double nominalVoltage = 12.0;
                        double drivingVelocityFeedForward = nominalVoltage / ModuleConstants.kDriveWheelFreeSpeedRps;

                        drivingConfig
                                .idleMode(IdleMode.kBrake)
                                .smartCurrentLimit(50);
                        drivingConfig.encoder
                                .positionConversionFactor(drivingFactor) // meters
                                .velocityConversionFactor(drivingFactor / 60.0); // meters per second
                        drivingConfig.closedLoop
                                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                                // These are example gains you may need to them for your own robot!
                                .pid(0.04, 0, 0)
                                .outputRange(-1, 1)
                                .feedForward.kV(drivingVelocityFeedForward);

                        turningConfig
                                .idleMode(IdleMode.kBrake)
                                .smartCurrentLimit(20);

                        turningConfig.absoluteEncoder
                                // Invert the turning encoder, since the output shaft rotates in the opposite
                                // direction of the steering motor in the MAXSwerve Module.
                                .inverted(true)
                                .positionConversionFactor(turningFactor) // radians
                                .velocityConversionFactor(turningFactor / 60.0) // radians per second
                                // This applies to REV Through Bore Encoder V2 (use REV_ThroughBoreEncoder for V1):
                                .apply(AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoderV2);

                turningConfig.closedLoop
                        .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
                        // These are example gains you may need to them for your own robot!
                        .pid(1, 0, 0)
                        .outputRange(-1, 1)
                        // Enable PID wrap around for the turning motor. This will allow the PID
                        // controller to go through 0 to get to the setpoint i.e. going from 350 degrees
                        // to 10 degrees will go through 0 rather than the other direction which is a
                        // longer route.
                        .positionWrappingEnabled(true)
                        .positionWrappingInputRange(0, turningFactor);
                }
        }
    
        public static final class Hopper {
                public static final SparkMaxConfig hopperConfig = new SparkMaxConfig();
                
                static {     

                        hopperConfig.closedLoop
                        .feedbackSensor(FeedbackSensor.kAlternateOrExternalEncoder)
                        .pid(0.01, 0, 0);
                        hopperConfig.inverted(false);

                        hopperConfig.alternateEncoder
                        .countsPerRevolution(8192)
                        // This applies to REV Through Bore Encoder V2 (use REV_ThroughBoreEncoder for V1):
                        .apply(AlternateEncoderConfig.Presets.REV_ThroughBoreEncoder);

                }
        }

        public static final class Climber {
                public static final SparkMaxConfig climberConfig = new SparkMaxConfig();

                static {
                        climberConfig.closedLoop
                        .pid(0, 0, 0);
                }
        }

        public static final class Intake {
                public static final SparkMaxConfig intakeConfig = new SparkMaxConfig();

                static {
                        intakeConfig.closedLoop
                        .pid(0.05, 0, 0);
                        intakeConfig.inverted(false);

                        intakeConfig.alternateEncoder
                        .countsPerRevolution(8192)
                        // This applies to REV Through Bore Encoder V2 (use REV_ThroughBoreEncoder for V1):
                        .apply(AlternateEncoderConfig.Presets.REV_ThroughBoreEncoder);
                }
        }
}
