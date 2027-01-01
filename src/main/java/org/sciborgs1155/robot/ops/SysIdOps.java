package org.sciborgs1155.robot.ops;

import org.sciborgs1155.robot.Robot;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.command3.sysid.SysIdRoutine.Direction;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.tunable.Tunables;

public class SysIdOps extends PeriodicOpMode {

  private final Robot robot;

  private final SysIdRoutine sysIdRoutine;

  /**
   * @param sub logged with telemetry the data
   */
  public void logging(Mechanism sub) {
    String robot = "Robot/";
    Tunables.publish(
        robot + sub.toString() + "/quasistatic forward",
        sysIdRoutine.quasistatic(Direction.FORWARD));
    Tunables.publish(
        robot + sub.toString() + "/quasistatic reverse",
        sysIdRoutine.quasistatic(Direction.REVERSE));
    Tunables.publish(
        robot + sub.toString() + "/dynamic forward", sysIdRoutine.dynamic(Direction.FORWARD));
    Tunables.publish(
        robot + sub.toString() + "/dymanic reverse", sysIdRoutine.dynamic(Direction.REVERSE));
  }

  /**
   * @param robot refs robot, sysid
   */
  public SysIdOps(Robot robot, SysIdIO sub, Mechanism sub1) {
    this.robot = robot;

    sysIdRoutine = sub.getSysIdRoutine();

    logging(sub1);
  }
}
