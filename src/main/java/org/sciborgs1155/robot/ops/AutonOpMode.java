// ******************** PROJECT TUMBLEWEED *********************/
// Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
// This work is licensed under the terms of the MIT license.  */
// Thank you 694! */
// *************************************************************/
package org.sciborgs1155.robot.ops;

import choreo.auto.AutoRoutine;
import java.util.function.Consumer;
import org.sciborgs1155.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;
import org.wpilib.util.Alert;

@Autonomous
public class AutonOpMode extends PeriodicOpMode {

  private static final Selectable<AutoRoutine> CHOOSER = new Selectable<>();

  private static final Selectable<AutoRoutine> AUTOS = new Selectable<>();
  private final Scheduler defaultScheduler;

  private static final Alert SELECTABLE_PUBLISH_ERROR =
      new Alert(
          "AutonChooserPublishFailure",
          "Could not publish the auton chooser Selectable to the backend",
          Alert.Level.HIGH);

  private final Robot robot;
  private AutoRoutine auto;

  private Command auton;

  /** ref robot, default scheduler */
  public AutonOpMode(Robot robot) {
    this.robot = robot;

    defaultScheduler = Scheduler.getDefault();

    setAuto(CHOOSER.getSelectedName(), CHOOSER.getSelected());

    // autos

    Tunables.publish("Auto Chooser", AUTOS);
  }

  private void setAuto(String name, AutoRoutine auton) {
    auto = auton;
    CHOOSER.getSelected();
    CHOOSER.add(name, auton);
  }

  /** ref the auto command */
  public final Command getCommand() {
    return this.auton;
  }

  private void ifNotNull(Consumer<AutoRoutine> consumer) {
    if (auto != null) {
      consumer.accept(auto);
    }
  }

  @Override
  public final void start() {

    auto = AUTOS.getSelected();

    ifNotNull(a -> defaultScheduler.schedule(getCommand()));
    this.startCallback();
  }

  /**
   * Start callback method for being overridden by extending autons
   *
   * <p>Will run after the command is scheduled and auto paths cleared from the display
   */
  private void startCallback() {}

  @Override
  public final void end() {
    ifNotNull(a -> defaultScheduler.cancel(getCommand()));
    this.endCallback();
  }

  @Override
  public final void close() {
    ifNotNull(a -> defaultScheduler.cancel(getCommand()));
    // ifNotNull(Auton::clearPaths);
    this.closeCallback();
  }

  /**
   * End callback method for being overridden by extending autons
   *
   * <p>Will run after the command is canceled and auto paths cleared from the display
   */
  public void endCallback() {}

  /**
   * Close callback method for being overridden by extending autons
   *
   * <p>Will run after the command is canceled, auto paths cleared from the display, and the chooser
   * listener is removed
   */
  public void closeCallback() {}
}
