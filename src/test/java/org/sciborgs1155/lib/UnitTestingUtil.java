package org.sciborgs1155.lib;

import static org.sciborgs1155.robot.Constants.PERIOD;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;
import org.wpilib.units.measure.Time;
import org.wpilib.util.WPIUtilJNI;

public final class UnitTestingUtil {
  public static final Time TICK_RATE = PERIOD;

  // Prevents instantiation
  private UnitTestingUtil() {}

  /** Sets up DS and initializes HAL with default values and asserts that it doesn't fail. */
  public static void setupTests() {
    WPIUtilJNI.Helper.setExtractOnStaticLoad(true);
    assert HAL.initialize() : "HAL failed to initialize";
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
   * Closes all mechanisms. Please call in an @AfterEach method!
   *
   * @param mechanisms All mechanisms that need to be closed
   */
  public static void reset(AutoCloseable... mechanisms) throws Exception {
    for (AutoCloseable mechanism : mechanisms) {
      mechanism.close();
    }
  }

  /**
   * Runs Scheduler and updates timer repeatedly to fast forward mechanisms and run commands.
   *
   * @param ticks The number of times Scheduler is run
   */
  public static void fastForward(Scheduler scheduler, int ticks) {
    for (int i = 0; i < ticks; i++) {
      scheduler.run();
      SimHooks.stepTiming(TICK_RATE.in(Seconds));
    }
  }

  /**
   * Fasts forward in time by running Scheduler and updating timer.
   *
   * @param time
   */
  public static void fastForward(Scheduler scheduler, Time time) {
    fastForward(scheduler, (int) (time.in(Seconds) / TICK_RATE.in(Seconds)));
  }

  /** Runs Scheduler and updates timer to fast forward mechanisms by 4 seconds and run commands. */
  public static void fastForward(Scheduler scheduler) {
    fastForward(scheduler, Seconds.of(4));
  }

  /**
   * Schedules a command and runs it until it ends. Be careful -- if the command you give never
   * ends, this will be an infinite loop!
   *
   * @param command
   */
  public static void runToCompletion(Scheduler scheduler, Command command) {
    scheduler.schedule(command);
    fastForward(scheduler, 1);
    while (scheduler.isScheduledOrRunning(command)) {
      fastForward(scheduler, 1);
    }
  }
}
