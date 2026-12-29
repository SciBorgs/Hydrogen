/********************* PROJECT TUMBLEWEED *********************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/* Thank you 694! */
/**************************************************************/
package org.sciborgs1155.robot.ops;

import java.util.function.Consumer;
import org.sciborgs1155.robot.Robot;
import org.sciborgs1155.robot.commands.Autos;
import org.wpilib.opmode.OpMode;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;
import org.wpilib.util.Alert;

public class AutonOpMode implements OpMode {

  protected static final Selectable<Autos> chooser = new Selectable<Autos>();
  private static final Alert selectablePublishError =
      new Alert(
          "AutonChooserPublishFailure",
          "Could not publish the auton chooser Selectable to the backend",
          Alert.Level.HIGH);

  static {
    if (!Tunables.publish("Auton", chooser)) {
      selectablePublishError.set(true);
    }
  }

  protected final Robot robot;
  protected Autos auto;

  public static void addDefaultAuton(String name, Autos auton) {
    chooser.addDefault(name, auton);
  }

  public static void addAuton(String name, Autos auton) {
    chooser.add(name, auton);
  }

  public AutonOpMode(Robot robot) {
    this.robot = robot;

    setAuto(chooser.getSelectedName(), chooser.getSelected());
    chooser.onChange(this::setAuto);
  }

  private void setAuto(String name, Autos auton) {
    auto = auton;
    // ifNotNull(Autos::displayPaths); displayPaths is an empty method
  }

  private void ifNotNull(Consumer<Autos> consumer) {
    if (auto != null) {
      consumer.accept(auto);
    }
  }

  @Override
  public final void start() {

    auto = chooser.getSelected();

    ifNotNull(a -> robot.defaultScheduler.schedule(a.getCommand()));
    this.startCallback();
  }

  /**
   * Start callback method for being overridden by extending autons
   *
   * <p>Will run after the command is scheduled and auto paths cleared from the display
   */
  protected void startCallback() {}

  @Override
  public final void end() {
    ifNotNull(a -> robot.defaultScheduler.cancel(a.getCommand()));
    this.endCallback();
  }

  @Override
  public final void close() {
    ifNotNull(a -> robot.defaultScheduler.cancel(a.getCommand()));
    // ifNotNull(Auton::clearPaths);
    chooser.onChange(null);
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
