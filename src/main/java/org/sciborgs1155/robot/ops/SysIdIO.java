package org.sciborgs1155.robot.ops;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.units.measure.Voltage;

public interface SysIdIO extends AutoCloseable {
  // all of the subsystems with sysid and systemscheck should implement this interface

  /**
   * @param voltage self explanatory
   */
  void setVoltage(Voltage voltage);

  /**
   * @return the action for the systems check
   */
  Command check();

  /** gets the step voltage */
  SysIdRoutine getSysIdRoutine();

  /** make an instance of the subsystem */
  Mechanism create();
}
