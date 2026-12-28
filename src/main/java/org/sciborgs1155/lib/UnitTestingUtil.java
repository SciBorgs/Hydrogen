package org.sciborgs1155.lib;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.units.measure.Time;
import org.wpilib.util.WPIUtilJNI;

public final class UnitTestingUtil {
  public static final Time TICK_RATE = Seconds.of(0.02);

  // Prevents instantiation
  private UnitTestingUtil() {}

  /** Sets up DS and initializes HAL with default values and asserts that it doesn't fail. */
  public static void setupTests() {
    WPIUtilJNI.Helper.setExtractOnStaticLoad(true);
    assert HAL.initialize();
    DriverStationSim.resetData();
    DriverStationSim.setEnabled(true);
    // DriverStationSim.setTest(true); // TODO: replace/remove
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
    for (AutoCloseable subsystem : subsystems) {
      subsystem.close();
    }
  }

  /**
   * Runs CommandScheduler and updates timer repeatedly to fast forward subsystems and run commands.
   *
   * @param ticks The number of times CommandScheduler is run
   */
  public static void fastForward(Scheduler scheduler, int ticks) {
    for (int i = 0; i < ticks; i++) {
      scheduler.run();
      SimHooks.stepTiming(TICK_RATE.in(Seconds));
    }
  }

  /**
   * Fasts forward in time by running CommandScheduler and updating timer.
   *
   * @param time
   */
  public static void fastForward(Scheduler scheduler, Time time) {
    fastForward(scheduler, (int) (time.in(Seconds) / TICK_RATE.in(Seconds)));
  }

  /**
   * Runs CommandScheduler and updates timer to fast forward subsystems by 4 seconds and run
   * commands.
   */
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
