package org.sciborgs1155.robot.ops;

import org.sciborgs1155.robot.Ports.OI;
import org.sciborgs1155.robot.Robot;
import org.wpilib.command3.Command;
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
  public SystemsCheck(Robot robot, SysIdIO sub1, SysIdIO sub2) {
    this.robot = robot;

    driver.a().ifTrue(checks(sub1, sub2));
  }

  /** puts the subsystem checks together, add more as you go along, this is just a placeholder */
  public Command checks(SysIdIO sub1, SysIdIO sub2) {
    return sub1.check().andThen(sub2.check()).named("checks");
  }
}
