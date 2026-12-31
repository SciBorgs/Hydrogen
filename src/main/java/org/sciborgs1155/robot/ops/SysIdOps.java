package org.sciborgs1155.robot.ops;

import com.ctre.phoenix6.SignalLogger;
import org.sciborgs1155.robot.Robot;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.command3.sysid.SysIdRoutine.Config;
import org.wpilib.command3.sysid.SysIdRoutine.Direction;
import org.wpilib.command3.sysid.SysIdRoutine.SysIdMechanism;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;
import org.wpilib.telemetry.Telemetry;

@Utility
public class SysIdOps extends PeriodicOpMode {

  private final Robot robot;

  private final SysIdRoutine sysIdRoutine;

  /**
   * @param sub logged with telemetry the data
   */
  public void logging(Mechanism sub) {
    String robot = "Robot/";
    Telemetry.log(
        robot + sub.toString() + "/quasistatic forward",
        sysIdRoutine.quasistatic(Direction.FORWARD));
    Telemetry.log(
        robot + sub.toString() + "/quasistatic reverse",
        sysIdRoutine.quasistatic(Direction.REVERSE));
    Telemetry.log(
        robot + sub.toString() + "/dynamic forward", sysIdRoutine.dynamic(Direction.FORWARD));
    Telemetry.log(
        robot + sub.toString() + "/dymanic reverse", sysIdRoutine.dynamic(Direction.REVERSE));
  }

  /**
   * @param robot refs robot, sysid
   */
  public SysIdOps(Robot robot, SysIdIO sub) {
    this.robot = robot;

    sysIdRoutine =
        new SysIdRoutine(
            new Config(
                sub.getRampRate(),
                sub.getStepVolt(),
                sub.getTimeout(),
                state -> SignalLogger.writeString(state + "state", state.toString())),
            new SysIdMechanism(sub::setVoltage, null, sub.getSub()));
  }
}
