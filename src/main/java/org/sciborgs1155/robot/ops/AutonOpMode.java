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

    setAuto(AUTOS.getSelectedName(), AUTOS.getSelected());

    // autos

    Tunables.publish("Auto Chooser", AUTOS);
  }

  private void setAuto(String name, AutoRoutine auton) {
    auto = auton;
    AUTOS.add(name, auton);
  }

  private void ifNotNull(Consumer<AutoRoutine> consumer) {
    if (auto != null) {
      consumer.accept(auto);
    }
  }

  @Override
  public final void start() {

    auto = AUTOS.getSelected();

    ifNotNull(a -> defaultScheduler.schedule(this.auton));
  }

  @Override
  public final void close() {
    ifNotNull(a -> defaultScheduler.cancel(this.auton));
  }
}
