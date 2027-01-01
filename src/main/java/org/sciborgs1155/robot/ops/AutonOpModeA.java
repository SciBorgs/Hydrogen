// ******************** PROJECT TUMBLEWEED *********************/
// Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
// This work is licensed under the terms of the MIT license.  */
// Thank you 694! */
// *************************************************************/
package org.sciborgs1155.robot.ops;

import org.sciborgs1155.robot.Ports.OI;
import org.sciborgs1155.robot.Robot;
import org.sciborgs1155.robot.drive.Drive;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

@Autonomous
public class AutonOpModeA extends PeriodicOpMode {
  private final Scheduler defaultScheduler;

  private final CommandXboxController driver = new CommandXboxController(OI.DRIVER);

  private final Robot robot;
  private final Command auto;

  private final Mechanism sub1;

  private final Drive drive;

  /** ref robot, default scheduler */
  public AutonOpModeA(Robot robot, Mechanism sub1) {
    this.robot = robot;
    this.sub1 = sub1;

    defaultScheduler = Scheduler.getDefault();

    drive = Drive.create(defaultScheduler);

    auto =
        Command.requiring(drive)
            .executing(co -> {
              co.fork(drive.driveTo(new Pose2d(0.0, 0.0, new Rotation2d(Math.PI))));
            })
            .named("sample auto");

    defaultScheduler.schedule(auto);
  }

  @Override
  public final void start() {}

  @Override
  public final void close() {}
}
