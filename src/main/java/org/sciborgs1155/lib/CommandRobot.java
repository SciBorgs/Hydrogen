package org.sciborgs1155.lib;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.framework.TimedRobot;

/**
 * @see https://github.com/wpilibsuite/allwpilib/pull/5939
 */
public class CommandRobot extends TimedRobot {

  protected CommandRobot() {
    this(DEFAULT_PERIOD);
  }

  protected CommandRobot(double period) {
    super(period);
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  @Override
  public void simulationPeriodic() {}

  @Override
  public void disabledPeriodic() {}

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopPeriodic() {}

  @Override
  public void utilityPeriodic() {}

  @Override
  public void utilityStart() {
    CommandScheduler.getInstance().cancelAll();
  }
}
