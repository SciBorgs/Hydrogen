package org.sciborgs1155.robot.ops;

import org.wpilib.units.measure.Voltage;

public interface SysIdIO extends AutoCloseable {
  void setVoltage(Voltage voltage);
}
