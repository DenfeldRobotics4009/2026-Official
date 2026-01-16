package frc.robot.subsystems;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class TurretSubsystem extends SubsystemBase{

     private static TurretSubsystem instance;

    public static  TurretSubsystem getInstance() {
        if (instance == null) {
          instance = new TurretSubsystem();
        }
        return instance;
    }

    private double gravity = 9.8; //const
    private double exitVelocity = 9; //variable
    private double yPos = 1.82; // const
    private double xDistance = 5.6; //variable

    public TurretSubsystem() {
         SmartDashboard.putNumber("xDistance", xDistance);
    }


    private double getYAngle() {
        final double gxsqr = gravity * Math.pow(xDistance, 2);
        final double yvsqr = 2 * yPos * Math.pow(exitVelocity, 2);
        final double insidesqrt = Math.sqrt(Math.pow(exitVelocity, 4) - gravity*(gxsqr+yvsqr));
        final double topOfFraction = Math.pow(exitVelocity, 2) + insidesqrt;
        final double bottomOfFraction = gravity * xDistance;
        final double insideArcTan = topOfFraction / bottomOfFraction;

        return Math.toDegrees(Math.atan(insideArcTan));
    }

    private void changePower() {
        if (xDistance >= 4.5) {
            exitVelocity = 9;
        } else if (xDistance >= 2.75) {
            exitVelocity = 8.1;
        } else if (xDistance >= 2) {
            exitVelocity = 7.2;
        } else {
            exitVelocity = 6.75;
        } 
    }


    @Override
    public void periodic() {
        xDistance = SmartDashboard.getNumber("xDistance", xDistance);
        SmartDashboard.putNumber("Angle", getYAngle());
        SmartDashboard.putNumber("eVel", exitVelocity);
        changePower();
    }
}
