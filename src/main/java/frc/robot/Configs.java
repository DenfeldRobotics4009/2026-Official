package frc.robot;

import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.AbsoluteEncoderConfig;
import com.revrobotics.spark.config.AlternateEncoderConfig;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import frc.robot.Constants.ModuleConstants;

public final class Configs {
        public static final class Turret {
                public static final SparkFlexConfig shooterFlywheelConfig = new SparkFlexConfig();
                public static final SparkMaxConfig turretRotationConfig = new SparkMaxConfig();
                public static final SparkMaxConfig hoodConfig = new SparkMaxConfig();
                static {
                        // Flywheel configs
                        shooterFlywheelConfig.closedLoop
                        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                        .pid(0.001, 0, 0.03)
                        .feedForward
                                .kV(0.00185)
                                .kA(0.001);
                                // Set MAXMotion parameters
                        shooterFlywheelConfig.closedLoop.maxMotion
                                .cruiseVelocity(6784)
                                .maxAcceleration(6000)
                                .allowedProfileError(5);
                                
                        shooterFlywheelConfig.inverted(true);
                        shooterFlywheelConfig.encoder.velocityConversionFactor(1);
                        shooterFlywheelConfig.encoder.positionConversionFactor(1);
                       
                        turretRotationConfig.inverted(true);
                        // Set soft limits for turret rotation
                        // turretRotationConfig.softLimit.forwardSoftLimit(Constants.TurretConstants.maxTurretAngleDegrees);
                        // turretRotationConfig.softLimit.forwardSoftLimitEnabled(true);
                        // turretRotationConfig.softLimit.reverseSoftLimit(Constants.TurretConstants.minTurretAngleDegrees);
                        // turretRotationConfig.softLimit.reverseSoftLimitEnabled(true);

                        turretRotationConfig.alternateEncoder
                                .countsPerRevolution(8192)
                                .inverted(false)
                                .positionConversionFactor(360 / 10) // degrees
                                .velocityConversionFactor((360 / 10) / 60.0) // degrees per second
                                // This applies to REV Through Bore Encoder V2 (use REV_ThroughBoreEncoder for V1):
                                .apply(AlternateEncoderConfig.Presets.REV_ThroughBoreEncoder);

                        hoodConfig.closedLoop
                        .pid(0, 0, 0)
                        .feedForward
                                .kV(0.000);
                        hoodConfig.alternateEncoder
                                .countsPerRevolution(8192)
                                .inverted(false)
                                .positionConversionFactor(360)
                                .velocityConversionFactor(360 /60)
                                .apply(AlternateEncoderConfig.Presets.REV_ThroughBoreEncoder);

                }
        }
        public static final class Agitator {
                public static final SparkMaxConfig kickerConfig = new SparkMaxConfig();
                static {
                        //TODO: slime out owen
                        kickerConfig.closedLoop
                                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                                .pid(0.0, 0, 0.00001) // TODO: tune these
                        .feedForward
                                .kV(0.00185);
                        kickerConfig.inverted(false);
                        kickerConfig.encoder.velocityConversionFactor(1);
                        kickerConfig.encoder.positionConversionFactor(1);
                        kickerConfig.closedLoop.maxMotion
                                .cruiseVelocity(6784)
                                .maxAcceleration(5000)
                                .allowedProfileError(10);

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
    
        public static final class Climber {
                public static final SparkMaxConfig climberConfig = new SparkMaxConfig();

                static {
                        climberConfig.closedLoop
                        .pid(0, 0, 0); // TODO: tune and foid
                        climberConfig.absoluteEncoder
                        .positionConversionFactor(1)
                        .inverted(false)
                        .apply(AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoderV2);
                }
        }

        public static final class Intake {
                public static final SparkMaxConfig armConfig = new SparkMaxConfig();
                public static final SparkMaxConfig armFollowerConfig = new SparkMaxConfig();

                static {
                        armConfig.inverted(false);

                        armConfig.absoluteEncoder
                        .positionConversionFactor(2 * Math.PI)
                        .inverted(true)
                        // This applies to REV Through Bore Encoder V2 (use REV_ThroughBoreEncoder for V1):
                        .apply(AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoderV2);

                        armFollowerConfig.inverted(true);

                        armFollowerConfig.absoluteEncoder
                        .positionConversionFactor(2 * Math.PI)
                        .inverted(true)
                        // This applies to REV Through Bore Encoder V2 (use REV_ThroughBoreEncoder for V1):
                        .apply(AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoderV2);
                }
        }
}
