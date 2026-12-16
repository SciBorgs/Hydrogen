package org.sciborgs1155.robot;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.command2.button.RobotModeTriggers.*;
import static org.sciborgs1155.lib.LoggingUtils.log;
import static org.sciborgs1155.robot.Constants.DEADBAND;
import static org.sciborgs1155.robot.Constants.PDH_CANPORT;
import static org.sciborgs1155.robot.Constants.PERIOD;
import static org.sciborgs1155.robot.Constants.TUNING;
import static org.sciborgs1155.robot.drive.DriveConstants.*;

import com.ctre.phoenix6.SignalLogger;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.NotLogged;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.system.DataLogManager;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.system.RobotController;
// import org.wpilib.smartdashboard.SendableChooser;
// import org.wpilib.smartdashboard.SmartDashboard;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import java.util.Arrays;
import java.util.Set;
import org.littletonrobotics.urcl.URCL;
import org.sciborgs1155.lib.CommandRobot;
import org.sciborgs1155.lib.FaultLogger;
import org.sciborgs1155.lib.InputStream;
import org.sciborgs1155.lib.Tracer;
import org.sciborgs1155.robot.Ports.OI;
import org.sciborgs1155.robot.commands.Alignment;
import org.sciborgs1155.robot.commands.Autos;
import org.sciborgs1155.robot.drive.Drive;
import org.sciborgs1155.robot.vision.Vision;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
@Logged
public class Robot extends CommandRobot {
  // INPUT DEVICES
  private final CommandXboxController operator = new CommandXboxController(OI.OPERATOR);
  private final CommandXboxController driver = new CommandXboxController(OI.DRIVER);

  private final PowerDistribution pdh = new PowerDistribution(PDH_CANPORT);

  // SUBSYSTEMS
  private final Drive drive = Drive.create();
  private final Vision vision = Vision.create();

  // COMMANDS
  // private final Alignment align = new Alignment(drive);

  @NotLogged private final SendableChooser<Command> autos = Autos.configureAutos(drive);

  @Logged private double speedMultiplier = Constants.FULL_SPEED_MULTIPLIER;

  /** The robot contains subsystems, OI devices, and commands. */
  public Robot() {
    super(PERIOD.in(Seconds));
    configureGameBehavior();
    configureBindings();

    // Warms up pathfinding commands, as the first run could have significant delays.
    // CommandScheduler.getInstance().schedule(align.warmupCommand());
  }

  @Override
  public void robotPeriodic() {
    Tracer.startTrace("commands");
    CommandScheduler.getInstance().run();
    Tracer.endTrace();
  }

  /** Configures basic behavior for different periods during the game. */
  private void configureGameBehavior() {
    // TODO: Add configs for all additional libraries, components, intersubsystem interaction
    // Configure logging with DataLogManager, Epilogue, and FaultLogger
    DataLogManager.start();
    SignalLogger.enableAutoLogging(true);
    addPeriodic(FaultLogger::update, 2);
    Epilogue.bind(this);

    FaultLogger.register(pdh);
    // Telemetry.log("Auto Chooser", autos);

    if (TUNING) {
      addPeriodic(
          () ->
              log(
                  "/Robot/camera transforms",
                  Arrays.stream(vision.cameraTransforms())
                      .map(
                          t ->
                              new Pose3d(
                                  drive
                                      .pose3d()
                                      .getTranslation()
                                      .plus(
                                          t.getTranslation()
                                              .rotateBy(drive.pose3d().getRotation())),
                                  t.getRotation().rotateBy(drive.pose3d().getRotation())))
                      .toArray(Pose3d[]::new),
                  Pose3d.struct),
          PERIOD.in(Seconds));
    }

    // Configure pose estimation updates every tick
    addPeriodic(
        () ->
            drive.updateEstimates(
                vision.estimatedGlobalPoses(drive.gyroHeading(), disabled().getAsBoolean())),
        PERIOD);

    RobotController.setBrownoutVoltages(6.0, 8.0); // TODO: magic numbers for now 

    if (isReal()) {
      URCL.start();
      pdh.clearStickyFaults();
      pdh.setSwitchableChannel(true);
    } else {
      DriverStation.silenceJoystickConnectionWarning(true);
      addPeriodic(() -> vision.simulationPeriodic(drive.pose()), PERIOD.in(Seconds));
    }
  }

  /** Configures trigger -> command bindings. */
  private void configureBindings() {
    // x and y are switched: we use joystick Y axis to control field x motion
    InputStream rawX = InputStream.of(driver::getLeftY).log("/Robot/raw x").negate();
    InputStream rawY = InputStream.of(driver::getLeftX).log("/Robot/raw y").negate();

    // Apply speed multiplier, deadband, square inputs, and scale translation to max speed
    InputStream r =
        InputStream.hypot(rawX, rawY)
            .log("/Robot/raw joystick")
            .scale(() -> speedMultiplier)
            .clamp(1.0)
            .deadband(DEADBAND, 1.0)
            .signedPow(2.0)
            .log("/Robot/processed joystick")
            .scale(MAX_SPEED.in(MetersPerSecond))
            .rateLimit(MAX_ACCEL.in(MetersPerSecondPerSecond));

    InputStream theta = InputStream.atan(rawX, rawY);

    // Split x and y components of translation input
    InputStream x =
        r.scale(theta.map(Math::cos))
            .log("/Robot/final x"); // .rateLimit(MAX_ACCEL.in(MetersPerSecondPerSecond));
    InputStream y =
        r.scale(theta.map(Math::sin))
            .log("/Robot/final y"); // .rateLimit(MAX_ACCEL.in(MetersPerSecondPerSecond));

    // Apply speed multiplier, deadband, square inputs, and scale rotation to max teleop speed
    InputStream omega =
        InputStream.of(driver::getRightX)
            .negate()
            .scale(() -> speedMultiplier)
            .clamp(1.0)
            .deadband(DEADBAND, 1.0)
            .signedPow(2.0)
            .scale(TELEOP_ANGULAR_SPEED.in(RadiansPerSecond))
            .rateLimit(MAX_ANGULAR_ACCEL.in(RadiansPerSecond.per(Second)));

    drive.setDefaultCommand(drive.drive(x, y, omega).withName("joysticks"));

    if (TUNING) {
      SignalLogger.enableAutoLogging(false);

      // manual .start() call is blocking, for up to 100ms
      teleop().onTrue(Commands.runOnce(() -> SignalLogger.start()));
      disabled().onTrue(Commands.runOnce(() -> SignalLogger.stop()));
    }

    autonomous().whileTrue(Commands.defer(autos::getSelected, Set.of(drive)).asProxy());

    utility().whileTrue(systemsCheck());

    driver.b().whileTrue(drive.zeroHeading());
    driver
        .leftBumper()
        .or(driver.rightBumper())
        .onTrue(Commands.runOnce(() -> speedMultiplier = Constants.SLOW_SPEED_MULTIPLIER))
        .onFalse(Commands.runOnce(() -> speedMultiplier = Constants.FULL_SPEED_MULTIPLIER));

    // TODO: Add any additional bindings.
  }

  /**
   * Command factory to make both controllers rumble.
   *
   * @param rumbleType The area of the controller to rumble.
   * @param strength The intensity of the rumble.
   * @return The command to rumble both controllers.
   */
  public Command rumble(RumbleType rumbleType, double strength) {
    return Commands.runOnce(
            () -> {
              driver.getHID().setRumble(rumbleType, strength);
              operator.getHID().setRumble(rumbleType, strength);
            })
        .andThen(Commands.waitSeconds(0.3))
        .finallyDo(
            () -> {
              driver.getHID().setRumble(rumbleType, 0);
              operator.getHID().setRumble(rumbleType, 0);
            });
  }

  /** Performs a systems check */
  public Command systemsCheck() {
    return Commands.sequence(drive.systemsCheck()).withName("Test Mechanisms");
  }

  @Override
  public void close() {
    super.close();
    try {
      drive.close();
    } catch (Exception ignored) {
    }
  }
}
