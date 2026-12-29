package org.sciborgs1155.lib;

import static org.sciborgs1155.robot.Constants.PERIOD;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;
import org.wpilib.units.measure.Time;

public final class UnitTestingUtil {
  public static final Time TICK_RATE = PERIOD;

  // Prevents instantiation
  private UnitTestingUtil() {}

  /** Sets up DS and initializes HAL with default values and asserts that it doesn't fail. */
  public static void setupTests() {
    assert HAL.initialize();
    TelemetryRegistry.registerBackend("/", new MockTelemetryBackend());
    // TODO: this supresses non-immutable and non-cloneable struct
    TelemetryRegistry.setReportWarning((path, message) -> {
      if (!message.contains("logging non-immutable and non-cloneable struct")) {
        System.err.println(path + ": " + message);
      }
    });
    TunableRegistry.registerBackend("/", new MockTunableBackend());
    DriverStationSim.resetData();
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(RobotMode.UTILITY);
    DriverStationSim.notifyNewData();
    FaultLogger.clear();
    FaultLogger.unregisterAll();
    SimHooks.restartTiming();
  }

  /**
   * Resets CommandScheduler and closes all subsystems. Please call in an @AfterEach method!
   *
   * @param subsystems All subsystems that need to be closed
   */
  public static void reset(AutoCloseable... subsystems) throws Exception {
    CommandScheduler.getInstance().unregisterAllSubsystems();
    CommandScheduler.getInstance().cancelAll();
    for (AutoCloseable subsystem : subsystems) {
      subsystem.close();
    }
  }

  /**
   * Runs CommandScheduler and updates timer repeatedly to fast forward subsystems and run commands.
   *
   * @param ticks The number of times CommandScheduler is run
   */
  public static void fastForward(int ticks) {
    for (int i = 0; i < ticks; i++) {
      CommandScheduler.getInstance().run();
      SimHooks.stepTiming(TICK_RATE.in(Seconds));
    }
  }

  /**
   * Fasts forward in time by running CommandScheduler and updating timer.
   *
   * @param time
   */
  public static void fastForward(Time time) {
    fastForward((int) (time.in(Seconds) / TICK_RATE.in(Seconds)));
  }

  /**
   * Runs CommandScheduler and updates timer to fast forward subsystems by 4 seconds and run
   * commands.
   */
  public static void fastForward() {
    fastForward(Seconds.of(4));
  }

  /**
   * Schedules and runs a command.
   *
   * @param command The command to run.
   */
  public static void run(Command command) {
    CommandScheduler.getInstance().schedule(command);
    CommandScheduler.getInstance().run();
  }

  /**
   * Schedules and runs a command.
   *
   * @param command The command to run.
   * @param runs The number of times CommandScheduler is run.
   */
  public static void run(Command command, int runs) {
    CommandScheduler.getInstance().schedule(command);
    fastForward(runs);
  }

  /**
   * Schedules a command and runs it until it ends. Be careful -- if the command you give never
   * ends, this will be an infinite loop!
   *
   * @param command
   */
  public static void runToCompletion(Command command) {
    CommandScheduler.getInstance().schedule(command);
    fastForward(1);
    while (command.isScheduled()) {
      fastForward(1);
    }
  }
}
