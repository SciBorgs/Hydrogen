package org.sciborgs1155.robot.ops;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Velocity;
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
  Voltage getStepVolt();

  /** self explanatory */
  Velocity<VoltageUnit> getRampRate();

  /** self explanatory */
  Time getTimeout();

  /** self explanatory */
  String getState();

  /** get subsystem */
  Mechanism getSub();
}
