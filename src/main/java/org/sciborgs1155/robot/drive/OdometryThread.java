package org.sciborgs1155.robot.drive;

import static org.sciborgs1155.robot.Constants.DRIVE_BUS;
import static org.sciborgs1155.robot.Constants.ODOMETRY_PERIOD;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import java.util.ArrayList;
import java.util.List;
import java.util.Queue;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.function.DoubleSupplier;
import org.sciborgs1155.robot.Robot;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Angle;

/**
 * A class for faster Talon Odometry using a faster thread.
 *
 * <p>Inspired by 6328's PhoenixOdometryThread.
 */
public class OdometryThread implements Runnable {
  private BaseStatusSignal[] talonSignals = new BaseStatusSignal[0];
  private final List<Queue<Double>> talonQueues = new ArrayList<>();
  private final List<DoubleSupplier> otherSignals = new ArrayList<>();
  private final List<Queue<Double>> otherQueues = new ArrayList<>();
  private final List<Queue<Double>> timestampQueues = new ArrayList<>();

  private static final boolean IS_CAN_FD = DRIVE_BUS.isNetworkFD();
  private static OdometryThread instance;

  private Thread thread;

  public static synchronized OdometryThread getInstance() {
    if (instance == null) {
      instance = new OdometryThread();
    }
    return instance;
  }

  /** Starts the odometry thread. */
  public synchronized void start() {
    if (!timestampQueues.isEmpty() && thread == null) {
      thread = new Thread(this, "OdometryThread");
      thread.setDaemon(true);
      thread.start();
    }
  }

  /**
   * Registers a Talon status signal for odometry updates.
   *
   * @param signal The status signal to register.
   * @return A queue containing the signal values.
   */
  public Queue<Double> registerSignal(StatusSignal<Angle> signal) {
    Queue<Double> queue = new ArrayBlockingQueue<>(20);
    Drive.LOCK.lock();
    try {
      BaseStatusSignal[] newSignals = new BaseStatusSignal[talonSignals.length + 1];
      System.arraycopy(talonSignals, 0, newSignals, 0, talonSignals.length);
      newSignals[talonSignals.length] = signal;
      talonSignals = newSignals;
      talonQueues.add(queue);
    } finally {
      Drive.LOCK.unlock();
    }
    return queue;
  }

  /**
   * Registers a generic double supplier for odometry updates.
   *
   * @param signal The double supplier to register.
   * @return A queue containing the signal values.
   */
  public Queue<Double> registerSignal(DoubleSupplier signal) {
    Queue<Double> queue = new ArrayBlockingQueue<>(20);
    Drive.LOCK.lock();
    try {
      otherSignals.add(signal);
      otherQueues.add(queue);
    } finally {
      Drive.LOCK.unlock();
    }
    return queue;
  }

  /**
   * Creates a new timestamp queue for odometry timing.
   *
   * @return A queue that will receive timestamps.
   */
  public Queue<Double> makeTimestampQueue() {
    Queue<Double> queue = new ArrayBlockingQueue<>(20);
    Drive.LOCK.lock();
    try {
      timestampQueues.add(queue);
    } finally {
      Drive.LOCK.unlock();
    }
    return queue;
  }

  @Override
  public void run() {
    while (true) {
      try {
        if (IS_CAN_FD && talonSignals.length > 0) {
          // reports errors if real, supresses in sim
          BaseStatusSignal.waitForAll(
              2.0 * ODOMETRY_PERIOD.in(Seconds), Robot.isReal(), talonSignals);
        } else {
          Thread.sleep(Math.round(ODOMETRY_PERIOD.in(Milliseconds)));
          // reports errors if real, supresses in sim
          if (talonSignals.length > 0) BaseStatusSignal.refreshAll(Robot.isReal(), talonSignals);
        }
      } catch (Exception e) {
        e.printStackTrace();
      }

      Drive.LOCK.lock();

      try {
        // Capable of measuring timestamps in nanoseconds
        double timestamp = RobotController.getMeasureTime().in(Seconds);

        double totalLatency = 0.0;
        for (BaseStatusSignal signal : talonSignals) {
          totalLatency += signal.getTimestamp().getLatency();
        }
        if (talonSignals.length > 0) {
          timestamp -= totalLatency / talonSignals.length;
        }

        // add updates to queues
        for (int i = 0; i < talonSignals.length; i++) {
          talonQueues.get(i).offer(talonSignals[i].getValueAsDouble());
        }
        for (int i = 0; i < otherSignals.size(); i++) {
          otherQueues.get(i).offer(otherSignals.get(i).getAsDouble());
        }
        for (Queue<Double> timestampQueue : timestampQueues) {
          timestampQueue.offer(timestamp);
        }
      } finally {
        Drive.LOCK.unlock();
      }
    }
  }
}
