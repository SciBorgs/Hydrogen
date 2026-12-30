package org.sciborgs1155.robot;

import static org.sciborgs1155.robot.Constants.DEADBAND;
import static org.sciborgs1155.robot.Constants.PDH_CANPORT;
import static org.sciborgs1155.robot.Constants.PERIOD;
import static org.sciborgs1155.robot.Constants.TUNING;
import static org.sciborgs1155.robot.drive.DriveConstants.*;
import static org.wpilib.command3.button.RobotModeTriggers.disabled;
import static org.wpilib.command3.button.RobotModeTriggers.teleop;
import static org.wpilib.command3.button.RobotModeTriggers.utility;
import static org.wpilib.telemetry.Telemetry.log;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.SignalLogger;
import java.util.Arrays;
import org.littletonrobotics.urcl.URCL;
import org.sciborgs1155.lib.FaultLogger;
import org.sciborgs1155.lib.InputStream;
import org.sciborgs1155.lib.Tracer;
import org.sciborgs1155.robot.Ports.OI;
import org.sciborgs1155.robot.commands.Alignment;
import org.sciborgs1155.robot.drive.Drive;
import org.sciborgs1155.robot.vision.Vision;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.RobotController;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * mechanisms, commands, and trigger mappings) should be declared here.
 */
@Logged
public class Robot extends OpModeRobot {
  private final Scheduler scheduler = Scheduler.getDefault();

  // INPUT DEVICES
  private final CommandXboxController operator = new CommandXboxController(OI.OPERATOR);
  private final CommandXboxController driver = new CommandXboxController(OI.DRIVER);

  private final PowerDistribution pdh = new PowerDistribution(PDH_CANPORT);

  // MECHANISMS
  private final Drive drive = Drive.create(scheduler);
  private final Vision vision = Vision.create();

  // COMMANDS
  private final Alignment align = new Alignment(drive);

  // NOPMD @NotLogged private final Selectable<Command> autos = Autos.configureAutos(drive);

  @Logged private double speedMultiplier = Constants.FULL_SPEED_MULTIPLIER;

  /** The robot contains mechanisms, OI devices, and commands. */
  public Robot() {
    super(PERIOD.in(Seconds));
    configureGameBehavior();
    configureBindings();

    // Warms up pathfinding commands, as the first run could have significant delays.
    scheduler.schedule(align.warmupCommand());
  }

  @Override
  public void robotPeriodic() {
    Tracer.startTrace("commands");
    scheduler.run();
    Epilogue.update(this);
    Tracer.endTrace();
  }

  @Override
  public void simulationPeriodic() {
    super.simulationPeriodic();
    drive.simulationPeriodic();
  }

  /** Configures basic behavior for different periods during the game. */
  private void configureGameBehavior() {
    // TODO: Add configs for all additional libraries, components, intermechanism interaction
    // Configure logging with DataLogManager, Epilogue, and FaultLogger
    DataLogManager.start();
    SignalLogger.enableAutoLogging(true);
    addPeriodic(FaultLogger::update, 2);

    log("Scheduler", scheduler);

    FaultLogger.register(pdh);
    // NOPMD Tunables.publish("Auto Chooser", autos);

    if (TUNING) {
      addPeriodic(
          () ->
              log(
                  "/Robot/camera transforms",
                  Arrays.stream(vision.cameraTransforms())
                      .map(t ->
                          new Pose3d(
                              drive
                                  .pose3d()
                                  .getTranslation()
                                  .plus(t.getTranslation().rotateBy(drive.pose3d().getRotation())),
                              t.getRotation().rotateBy(drive.pose3d().getRotation())))
                      .toArray(Pose3d[]::new),
                  Pose3d.struct),
          PERIOD.in(Seconds));

      // Configure pose estimation updates every tick
      addPeriodic(
          () ->
              drive.updateEstimates(
                  vision.estimatedGlobalPoses(drive.gyroHeading(), disabled().getAsBoolean())),
          PERIOD.in(Seconds));
    }

    RobotController.setBrownoutVoltages(6.0, 8.0); // TODO: magic numbers for now

    if (isReal()) {
      URCL.start();
      pdh.clearStickyFaults();
      pdh.setSwitchableChannel(true);
    } else {
      DriverStationBackend.silenceJoystickConnectionAlert(true);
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
            .log("/Robot/final x"); // NOPMD .rateLimit(MAX_ACCEL.in(MetersPerSecondPerSecond));
    InputStream y =
        r.scale(theta.map(Math::sin))
            .log("/Robot/final y"); // NOPMD .rateLimit(MAX_ACCEL.in(MetersPerSecondPerSecond));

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

    drive.setDefaultCommand(drive.drive(x, y, omega));

    if (TUNING) {
      SignalLogger.enableAutoLogging(false);

      // manual .start() call is blocking, for up to 100ms
      teleop().onTrue(Command.noRequirements(co -> SignalLogger.start()).named(""));
      disabled().onTrue(Command.noRequirements(co -> SignalLogger.stop()).named(""));
    }

    // NOPMD autonomous().whileTrue(Commands.defer(autos::getSelected, Set.of(drive)).asProxy());
    // TODO: Make our own AutoOpMode or use Choreo's

    utility().whileTrue(systemsCheck());

    driver.dpadUp().whileTrue(drive.zeroHeading());
    driver
        .leftBumper()
        .or(driver.rightBumper())
        .onTrue(
            Command.noRequirements(co -> speedMultiplier = Constants.SLOW_SPEED_MULTIPLIER)
                .named(""))
        .onFalse(
            Command.noRequirements(co -> speedMultiplier = Constants.FULL_SPEED_MULTIPLIER)
                .named(""));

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
    return Command.noRequirements(
            co -> {
              driver.getHID().setRumble(rumbleType, strength);
              operator.getHID().setRumble(rumbleType, strength);

              co.wait(Seconds.of(0.3));

              driver.getHID().setRumble(rumbleType, 0);
              operator.getHID().setRumble(rumbleType, 0);
            })
        .named("The Rumbling");
  }

  /** Performs a systems check */
  public Command systemsCheck() {
    return Command.sequence(drive.systemsCheck()).named("Test Mechanisms");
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
