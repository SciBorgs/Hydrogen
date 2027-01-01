package org.sciborgs1155.robot.ops;

import org.sciborgs1155.robot.Ports.OI;
import org.sciborgs1155.robot.Robot;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;

@Utility
public class SystemsCheck extends PeriodicOpMode {
  private final Robot robot;

  private final CommandXboxController operator = new CommandXboxController(OI.OPERATOR);
  private final CommandXboxController driver = new CommandXboxController(OI.DRIVER);

  /**
   * @param robot refs robot
   */
  public SystemsCheck(Robot robot) {
    this.robot = robot;

    driver.a().onTrue(robot.sysChecks());
  }
}
