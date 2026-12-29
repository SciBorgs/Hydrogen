package org.sciborgs1155.robot.ops;

import org.wpilib.command2.Command;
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
}
