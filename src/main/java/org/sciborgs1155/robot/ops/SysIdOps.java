package org.sciborgs1155.robot.ops;

import com.ctre.phoenix6.SignalLogger;
import org.sciborgs1155.robot.Ports.OI;
import org.sciborgs1155.robot.Robot;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.command2.sysid.SysIdRoutine.Config;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;
import org.wpilib.command2.sysid.SysIdRoutine.Mechanism;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Velocity;
import org.wpilib.units.measure.Voltage;

@Utility
public class SysIdOps extends PeriodicOpMode {

  private final Robot robot;

  private SysIdRoutine sysIdRoutine;

  private final CommandXboxController operator = new CommandXboxController(OI.OPERATOR);
  private final CommandXboxController driver = new CommandXboxController(OI.DRIVER);

  //   private final NetworkTable table;

  /**
   * @param RAMP_RATE
   * @param STEP_VOLTAGE
   * @param TIMEOUT
   * @param state
   * @param sub
   * @param subsystem
   * @return sysidroutine
   */
  public SysIdRoutine sysid(
      Velocity<VoltageUnit> rampRate,
      Voltage stepVolt,
      Time timeout,
      String state,
      SysIdIO sub,
      Subsystem subsystem) {
    sysIdRoutine =
        new SysIdRoutine(
            new Config(
                rampRate,
                stepVolt,
                timeout,
                state1 -> SignalLogger.writeString(state1 + "state", state1.toString())),
            new Mechanism(sub::setVoltage, null, subsystem));
    return sysIdRoutine;
  }

  /**
   * @param sub logged with telemetry the data
   */
  public void logging(Subsystem sub) {
    Telemetry.log(
        "Robot/" + sub.toString() + "/quasistatic forward",
        sysIdRoutine
            .quasistatic(Direction.FORWARD)
            .withName(sub.toString() + "quasistatic forward"));
    Telemetry.log(
        "Robot/" + sub.toString() + "/quasistatic reverse",
        sysIdRoutine
            .quasistatic(Direction.REVERSE)
            .withName(sub.toString() + "quasistatic reverse"));
    Telemetry.log(
        "Robot/" + sub.toString() + "/dynamic forward",
        sysIdRoutine.dynamic(Direction.FORWARD).withName(sub.toString() + "dynamic forward"));
    Telemetry.log(
        "Robot/" + sub.toString() + "/dymanic reverse",
        sysIdRoutine.dynamic(Direction.REVERSE).withName(sub.toString() + "dynamic reverse"));
  }

  /**
   * @param robot refs robot, sysid
   */
  public SysIdOps(Robot robot) {
    this.robot = robot;
    this.sysIdRoutine = sysIdRoutine;
  }

  public void periodic() {
    driver.leftBumper().onTrue(sysIdRoutine.quasistatic(Direction.FORWARD));
    driver.rightBumper().onTrue(sysIdRoutine.quasistatic(Direction.REVERSE));
    driver.leftTrigger().onTrue(sysIdRoutine.dynamic(Direction.FORWARD));
    driver.rightTrigger().onTrue(sysIdRoutine.dynamic(Direction.REVERSE));
  }
}
