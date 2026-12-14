package org.sciborgs1155.robot.arm;

import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import pabeles.concurrency.IntOperatorTask.Min;
import edu.wpi.first.units.Units;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;

import org.sciborgs1155.robot.arm.ArmConstants.*;

public class SimArm implements ArmIO {
    private final SingleJointedArmSim sim = new SingleJointedArmSim(
          ArmConstants.GEARBOX,
          ArmConstants.GEARING,
          ArmConstants.MOI,
          ArmConstants.ARM_LENGTH.in(Meters),
          ArmConstants.MIN_ANGLE.in(Radians),
          ArmConstants.MAX_ANGLE.in(Radians),
          true,
          ArmConstants.DEFAULT_ANGLE.in(Radians));
    );
}