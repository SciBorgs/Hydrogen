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
  }

  /**
   * @param sub1
   * @param sub2 add the specific subsystems to do the checks on
   */
  public void periodic(SysIdIO sub1, SysIdIO sub2) {
    driver.a().onTrue(sub1.check());
    driver.b().onTrue(sub2.check());
  }
}
