package org.sciborgs1155.robot.commands;

import static java.lang.Math.log;
import static org.sciborgs1155.robot.FieldConstants.allianceFromPose;
import static org.wpilib.telemetry.Telemetry.log;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Seconds;

import java.util.function.Supplier;
import org.sciborgs1155.lib.FaultLogger;
import org.sciborgs1155.lib.FaultLogger.Fault;
import org.sciborgs1155.lib.FaultLogger.FaultType;
import org.sciborgs1155.lib.Tracer;
import org.sciborgs1155.lib.pathfinding.RepulsorFieldPlanner;
import org.sciborgs1155.robot.drive.Drive;
import org.sciborgs1155.robot.drive.DriveConstants;
import org.sciborgs1155.robot.drive.DriveConstants.Translation;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.epilogue.NotLogged;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

public class Alignment {
  @NotLogged private final Drive drive;

  private final RepulsorFieldPlanner planner = new RepulsorFieldPlanner();

  private final Fault alternateAlliancePathfinding =
      new Fault(
          "Alternate Alliance Pathfinding",
          "The robot is attempting to pathfind to a pose on the other alliance.",
          FaultType.WARNING);

  /**
   * Constructor for an Alignment command object.
   *
   * @param drive The operated drivetrain.
   * @param elevator The operated elevator.
   */
  public Alignment(Drive drive) {
    this.drive = drive;
  }

  /**
   * Moves the robot relative to the current pose, given a transform.
   *
   * @param transform A transform to move by.
   * @return A Command that drives to the transformed pose.
   */
  public Command moveRobotRelative(Transform2d transform) {
    return drive.driveTo(() -> drive.pose().transformBy(transform));
  }

  /**
   * Aligns to a supplied goal pose.
   *
   * @param goal The field pose to align to.
   * @return A Command to pathfind align to the pose.
   */
  public Command alignTo(Supplier<Pose2d> goal) {
    return Command.noRequirements(
            co -> {
              log("/Robot/alignment/goal pose", goal.get(), Pose2d.struct);
              co.await(pathfind(goal, Meters.of(1)));
              Command driveTo = drive.driveTo(goal);
              co.await(driveTo);
              while (onSameAlliance(goal) && Scheduler.getDefault().isScheduledOrRunning(driveTo)) {
                co.yield();
              }
            })
        .named("Align to goal");
  }

  /**
   * Pathfinds around obstacles and drives to a certain pose on the field.
   *
   * @param goal The field pose to pathfind to.
   * @param maxSpeed The maximum speed the path will command the drivetrain to.
   * @return A Command to pathfind to an onfield pose.
   */
  public Command pathfind(Supplier<Pose2d> goal, LinearVelocity maxSpeed, Distance tolerance) {
    return Command.noRequirements(
            co -> {
              while (onSameAlliance(goal)
                  && !drive.atTranslation(goal.get().getTranslation(), tolerance)) {
                Tracer.startTrace("repulsor pathfinding");
                planner.setGoal(goal.get().getTranslation());
                drive.goToSample(
                    planner.getCmd(
                        drive.pose(),
                        drive.fieldRelativeChassisVelocities(),
                        maxSpeed.in(MetersPerSecond),
                        true),
                    goal.get().getRotation());
                Tracer.endTrace();
                co.yield();
              }
            })
        .named("pathfind");
  }

  private boolean onSameAlliance(Supplier<Pose2d> goal) {
    return !FaultLogger.report(
        allianceFromPose(goal.get()) != allianceFromPose(drive.pose()),
        alternateAlliancePathfinding);
  }

  /**
   * Pathfinds around obstacles and drives to a certain pose on the field.
   *
   * @param goal The field pose to pathfind to.
   * @return A Command to pathfind to an onfield pose.
   */
  public Command pathfind(Supplier<Pose2d> goal, Distance tolerance) {
    return pathfind(goal, DriveConstants.MAX_SPEED.times(0.7), tolerance);
  }

  /**
   * Pathfinds around obstacles and drives to a certain pose on the field.
   *
   * @param goal The field pose to pathfind to.
   * @return A Command to pathfind to an onfield pose.
   */
  public Command pathfind(Supplier<Pose2d> goal, LinearVelocity maxSpeed) {
    return pathfind(goal, maxSpeed, Translation.TOLERANCE);
  }

  /**
   * Pathfinds around obstacles and drives to a certain pose on the field.
   *
   * @param goal The field pose to pathfind to.
   * @return A Command to pathfind to an onfield pose.
   */
  public Command pathfind(Supplier<Pose2d> goal) {
    return pathfind(goal, Translation.TOLERANCE);
  }

  /**
   * Warms up the pathfind command by telling drive to drive to itself.
   *
   * @return A warmup command that pathfinds to the robot's current position.
   */
  public Command warmupCommand() {
    return Command.noRequirements(
            co -> {
              co.fork(pathfind(() -> drive.pose(), MetersPerSecond.of(0)));
              co.wait(Seconds.of(3));
              System.out.println("[Alignment] Finished warmup");
            })
        .named("Warmup Command");
  }
}
