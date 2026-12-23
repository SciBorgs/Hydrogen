package org.sciborgs1155.robot.arm;

import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;


import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Seconds;

import org.sciborgs1155.robot.Constants;
//import org.sciborgs1155.robot.arm.ArmConstants.*;

public class SimArm implements ArmIO {
    private final SingleJointedArmSim arm = new SingleJointedArmSim(
          ArmConstants.GEARBOX,
          ArmConstants.GEARING,
          ArmConstants.MOI,
          ArmConstants.ARM_LENGTH.in(Meters),
          ArmConstants.MIN_ANGLE.in(Radians),
          ArmConstants.MAX_ANGLE.in(Radians),
          true,
          ArmConstants.DEFAULT_ANGLE.in(Radians)
    );
    
    public SimArm() {
        arm.update(0); // set up sim
    }

    @Override 
    public double position() {
        return arm.getAngleRads();
    }

    @Override 
    public double velocity() {
        return arm.getVelocityRadPerSec();
    }

    @Override 
    public void setVoltage(double v) {
        arm.setInputVoltage(v);
        arm.update(Constants.PERIOD.in(Seconds));
    }

    @Override 
    public void close() {} // nothing goes here
}