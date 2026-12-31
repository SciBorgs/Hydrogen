package org.sciborgs1155.robot.commands;

// import static org.sciborgs1155.robot.Constants.Robot.MASS;
// import static org.sciborgs1155.robot.Constants.Robot.MOI;
// import static org.sciborgs1155.robot.Constants.alliance;
// import static org.sciborgs1155.robot.drive.DriveConstants.MAX_SPEED;
// import static org.sciborgs1155.robot.drive.DriveConstants.MODULE_OFFSET;
// import static org.sciborgs1155.robot.drive.DriveConstants.WHEEL_COF;
// import static org.sciborgs1155.robot.drive.DriveConstants.WHEEL_RADIUS;

// import com.pathplanner.lib.auto.AutoBuilder;
// import com.pathplanner.lib.auto.NamedCommands;
// import com.pathplanner.lib.config.ModuleConfig;
// import com.pathplanner.lib.config.PIDConstants;
// import com.pathplanner.lib.config.RobotConfig;
// import com.pathplanner.lib.controllers.PPHolonomicDriveController;
// import org.sciborgs1155.robot.drive.Drive;
// import org.sciborgs1155.robot.drive.DriveConstants.ControlMode;
// import org.sciborgs1155.robot.drive.DriveConstants.ModuleConstants.Driving;
// import org.sciborgs1155.robot.drive.DriveConstants.Rotation;
// import org.sciborgs1155.robot.drive.DriveConstants.Translation;
// import org.wpilib.command3.Command;
// import org.wpilib.driverstation.Alliance;
// import org.wpilib.epilogue.NotLogged;
// import org.wpilib.math.system.DCMotor;
// import org.wpilib.tunable.Selectable;

// The autos are commented out until they are rewritten. Once that code is gone, PMD fails the build
// until this annotation is removed too.
@SuppressWarnings("PMD.CommentedOutCode")
public final class Autos {
  // // Prevents instantiation
  // private Autos() {}

  // /** Configures autos with auto chooser and AutoBuilder */
  // @NotLogged
  // public static Selectable<Command> configureAutos(Drive drive) {
  //   AutoBuilder.configure(
  //       drive::pose,
  //       drive::resetOdometry,
  //       drive::robotRelativeChassisVelocities,
  //       (s, g) -> drive.setChassisVelocities(s, ControlMode.OPEN_LOOP_VELOCITY),
  //       new PPHolonomicDriveController(
  //           new PIDConstants(Translation.P, Translation.I, Translation.D),
  //           new PIDConstants(Rotation.P, Rotation.I, Rotation.D)),
  //       new RobotConfig(
  //           MASS,
  //           MOI,
  //           new ModuleConfig(
  //               WHEEL_RADIUS,
  //               MAX_SPEED,
  //               WHEEL_COF,
  //               DCMotor.getKrakenX60(1).withReduction(Driving.GEARING),
  //               Driving.STATOR_LIMIT,
  //               1),
  //           MODULE_OFFSET),
  //       () -> alliance() == Alliance.RED,
  //       drive);

  //   NamedCommands.registerCommand("example", Command.noRequirements((co) -> {}));

  //   Selectable<Command> chooser = AutoBuilder.buildAutoChooser();
  //   chooser.add("no auto", Commands.none());
  //   return chooser;
  // }
}
