package org.sciborgs1155.robot.drive;

import static java.lang.Math.atan;
import static org.sciborgs1155.robot.Constants.PERIOD;
import static org.sciborgs1155.robot.Constants.TUNING;
import static org.sciborgs1155.robot.Constants.allianceRotation;
import static org.sciborgs1155.robot.Ports.Drive.*;
import static org.sciborgs1155.robot.drive.DriveConstants.*;
import static org.wpilib.telemetry.Telemetry.log;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import choreo.trajectory.SwerveSample;
import com.ctre.phoenix6.SignalLogger;
import java.util.Arrays;
import java.util.DoubleSummaryStatistics;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.photonvision.EstimatedRobotPose;
import org.sciborgs1155.lib.FaultLogger;
import org.sciborgs1155.lib.FaultLogger.FaultType;
import org.sciborgs1155.lib.InputStream;
import org.sciborgs1155.lib.Tracer;
import org.sciborgs1155.robot.FieldConstants;
import org.sciborgs1155.robot.Robot;
import org.sciborgs1155.robot.drive.DriveConstants.Assisted;
import org.sciborgs1155.robot.drive.DriveConstants.ControlMode;
import org.sciborgs1155.robot.drive.DriveConstants.ModuleConstants.Driving;
import org.sciborgs1155.robot.drive.DriveConstants.ModuleConstants.Turning;
import org.sciborgs1155.robot.drive.DriveConstants.Rotation;
import org.sciborgs1155.robot.drive.DriveConstants.Skid;
import org.sciborgs1155.robot.drive.DriveConstants.Translation;
import org.sciborgs1155.robot.vision.Vision.PoseEstimate;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.command3.sysid.SysIdRoutine.Direction;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.NotLogged;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.smartdashboard.FieldObject2d;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

public class Drive implements Mechanism, AutoCloseable {
  private final Scheduler scheduler;
  // Modules
  private final ModuleIO frontLeft;
  private final ModuleIO frontRight;
  private final ModuleIO rearLeft;
  private final ModuleIO rearRight;

  private final List<ModuleIO> modules;

  private final BooleanSupplier[] modulesStalling = new BooleanSupplier[4];

  // Gyro, navX2-MXP
  private final GyroIO gyro;
  @Logged private Rotation2d simRotation = Rotation2d.ZERO;
  private Optional<Alliance> headingAlliance = MatchState.getAlliance();
  private boolean poseSet;
  public final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(MODULE_OFFSET);

  // Max accelerations
  @NotLogged
  private static final TunableDouble TUNABLE_MAX_ACCEL =
      Tunables.addDouble("drive/max/max accel", MAX_ACCEL.in(MetersPerSecondPerSecond));

  @NotLogged
  private static final TunableDouble TUNABLE_MAX_TILT_ACCEL =
      Tunables.addDouble("drive/max/max tilt accel", MAX_TILT_ACCEL.in(MetersPerSecondPerSecond));

  @NotLogged
  private static final TunableDouble TUNABLE_MAX_SKID_ACCEL =
      Tunables.addDouble("drive/max/max skid accel", MAX_SKID_ACCEL.in(MetersPerSecondPerSecond));

  // Odometry and pose estimation
  private final SwerveDrivePoseEstimator odometry;

  private ChassisVelocities desiredVelocities = new ChassisVelocities();
  private ChassisVelocities prevVelocities = new ChassisVelocities();

  // Faster Odometry
  private SwerveModulePosition[] lastPositions;
  private Rotation2d lastHeading;
  public static final ReentrantLock LOCK = new ReentrantLock();

  @Logged private final Field2d field2d = new Field2d();
  private final FieldObject2d[] modules2d;

  // Characterization routines
  private final SysIdRoutine translationCharacterization;
  private final SysIdRoutine rotationalCharacterization;

  // Movement automation
  @NotLogged
  private final ProfiledPIDController translationController =
      new ProfiledPIDController(
          Translation.P,
          Translation.I,
          Translation.D,
          new TrapezoidProfile.Constraints(
              MAX_SPEED.in(MetersPerSecond), MAX_ACCEL.in(MetersPerSecondPerSecond)));

  @NotLogged
  private final PIDController rotationController =
      new PIDController(Rotation.P, Rotation.I, Rotation.D);

  /**
   * A factory to create a new swerve drive based on the type of module used / real or simulation.
   */
  public static Drive create(Scheduler scheduler) {
    if (Robot.isReal()) {
      return switch (TYPE) {
        case TALON ->
            new Drive(
                scheduler,
                new ReduxGyro(),
                new TalonModule(
                    FRONT_LEFT_DRIVE,
                    FRONT_LEFT_TURNING,
                    FRONT_LEFT_CANCODER,
                    ANGULAR_OFFSETS.get(0),
                    Driving.FF_CONSTANTS.get(0),
                    Turning.FF_CONSTANTS.get(0),
                    Turning.PID_CONSTANTS.get(0),
                    "FL",
                    false),
                new TalonModule(
                    FRONT_RIGHT_DRIVE,
                    FRONT_RIGHT_TURNING,
                    FRONT_RIGHT_CANCODER,
                    ANGULAR_OFFSETS.get(1),
                    Driving.FF_CONSTANTS.get(1),
                    Turning.FF_CONSTANTS.get(1),
                    Turning.PID_CONSTANTS.get(1),
                    "FR",
                    true),
                new TalonModule(
                    REAR_LEFT_DRIVE,
                    REAR_LEFT_TURNING,
                    REAR_LEFT_CANCODER,
                    ANGULAR_OFFSETS.get(2),
                    Driving.FF_CONSTANTS.get(2),
                    Turning.FF_CONSTANTS.get(2),
                    Turning.PID_CONSTANTS.get(2),
                    "RL",
                    false),
                new TalonModule(
                    REAR_RIGHT_DRIVE,
                    REAR_RIGHT_TURNING,
                    REAR_RIGHT_CANCODER,
                    ANGULAR_OFFSETS.get(3),
                    Driving.FF_CONSTANTS.get(3),
                    Turning.FF_CONSTANTS.get(3),
                    Turning.PID_CONSTANTS.get(3),
                    "RR",
                    true));

        case SPARK ->
            new Drive(
                scheduler,
                new ReduxGyro(),
                new SparkModule(
                    FRONT_LEFT_DRIVE,
                    FRONT_LEFT_TURNING,
                    ANGULAR_OFFSETS.get(0),
                    Driving.FF_CONSTANTS.get(0),
                    Turning.FF_CONSTANTS.get(0),
                    Turning.PID_CONSTANTS.get(0),
                    "FL",
                    true),
                new SparkModule(
                    FRONT_RIGHT_DRIVE,
                    FRONT_RIGHT_TURNING,
                    ANGULAR_OFFSETS.get(1),
                    Driving.FF_CONSTANTS.get(1),
                    Turning.FF_CONSTANTS.get(1),
                    Turning.PID_CONSTANTS.get(1),
                    "FR",
                    true),
                new SparkModule(
                    REAR_LEFT_DRIVE,
                    REAR_LEFT_TURNING,
                    ANGULAR_OFFSETS.get(2),
                    Driving.FF_CONSTANTS.get(2),
                    Turning.FF_CONSTANTS.get(2),
                    Turning.PID_CONSTANTS.get(2),
                    "RL",
                    true),
                new SparkModule(
                    REAR_RIGHT_DRIVE,
                    REAR_RIGHT_TURNING,
                    ANGULAR_OFFSETS.get(3),
                    Driving.FF_CONSTANTS.get(3),
                    Turning.FF_CONSTANTS.get(3),
                    Turning.PID_CONSTANTS.get(3),
                    "RR",
                    true));
      };
    } else {
      return new Drive(
          scheduler,
          new NoGyro(),
          new SimModule("FL"),
          new SimModule("FR"),
          new SimModule("RL"),
          new SimModule("RR"));
    }
  }

  /** A factory to create a nonexistent swerve drive. */
  public static Drive none() {
    return new Drive(
        Scheduler.getDefault(),
        new NoGyro(),
        new NoModule(),
        new NoModule(),
        new NoModule(),
        new NoModule());
  }

  /** A swerve drive mechanism containing four {@link ModuleIO} modules and a gyroscope. */
  public Drive(
      Scheduler scheduler,
      GyroIO gyro,
      ModuleIO frontLeft,
      ModuleIO frontRight,
      ModuleIO rearLeft,
      ModuleIO rearRight) {
    this.scheduler = scheduler;
    // Swerve drive bits
    this.gyro = gyro;
    this.frontLeft = frontLeft;
    this.frontRight = frontRight;
    this.rearLeft = rearLeft;
    this.rearRight = rearRight;

    // Module lists
    modules = List.of(this.frontLeft, this.frontRight, this.rearLeft, this.rearRight);
    modules2d = new FieldObject2d[modules.size()];

    // Faster odometry
    lastPositions = modulePositions();

    for (int i = 0; i < modules.size(); i++) {
      ModuleIO m = modules.get(i);
      modulesStalling[i] =
          new Trigger(() ->
              Math.abs(m.desiredState().velocity) > 0.3 && Math.abs(m.state().velocity) < 0.1)
              .debounce(Seconds.of(0.2), DebounceType.RISING)
              .debounce(Seconds.of(0.04), DebounceType.FALLING);
    }

    // Characterization
    translationCharacterization =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.per(Second).of(1),
                Volts.of(4),
                Seconds.of(5),
                state -> SignalLogger.writeString("translation state", state.toString())),
            new SysIdRoutine.SysIdMechanism(
                volts ->
                    modules.forEach(m -> m.updateInputsDrive(Rotation2d.ZERO, volts.in(Volts))),
                null,
                this,
                "drive"));
    rotationalCharacterization =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.per(Second).of(1),
                Volts.of(4),
                Seconds.of(5),
                state -> SignalLogger.writeString("rotation state", state.toString())),
            new SysIdRoutine.SysIdMechanism(
                volts -> {
                  modules.forEach(module -> module.updateInputsTurn(volts.in(Volts)));
                },
                null,
                this,
                "drive"));

    Rotation2d startHeading = allianceRotation();
    gyro.reset(startHeading);
    simRotation = startHeading;
    lastHeading = startHeading;
    odometry =
        new SwerveDrivePoseEstimator(
            kinematics, lastHeading, lastPositions, new Pose2d(0, 0, startHeading));

    for (int i = 0; i < modules.size(); i++) {
      var module = modules.get(i);
      modules2d[i] = field2d.getObject("module-" + module.name());
    }

    translationController.setTolerance(Translation.TOLERANCE.in(Meters));
    rotationController.enableContinuousInput(0, 2 * Math.PI);
    rotationController.setTolerance(Rotation.TOLERANCE.in(Radians));

    OdometryThread.getInstance().start();
    scheduler.addPeriodic(this::periodic);

    if (TUNING) {
      Tunables.publish(
          "Robot/translation/quasistatic forward",
          translationCharacterization.quasistatic(Direction.FORWARD));
      Tunables.publish(
          "Robot/translation/dynamic forward",
          translationCharacterization.dynamic(Direction.FORWARD));
      Tunables.publish(
          "Robot/translation/quasistatic backward",
          translationCharacterization.quasistatic(Direction.REVERSE));
      Tunables.publish(
          "Robot/translation/dynamic backward",
          translationCharacterization.dynamic(Direction.REVERSE));
      Tunables.publish(
          "Robot/rotation/quasistatic forward",
          rotationalCharacterization.quasistatic(Direction.FORWARD));
      Tunables.publish(
          "Robot/rotation/dynamic forward", rotationalCharacterization.dynamic(Direction.FORWARD));
      Tunables.publish(
          "Robot/rotation/quasistatic backward",
          rotationalCharacterization.quasistatic(Direction.REVERSE));
      Tunables.publish(
          "Robot/rotation/dynamic backward", rotationalCharacterization.dynamic(Direction.REVERSE));

      Tunables.publish("drive/translation", translationController);
      Tunables.publish("drive/rotation", rotationController);
    }
  }

  /**
   * @return The currently-estimated pose of the robot.
   */
  @Logged
  public Pose2d pose() {
    return odometry.getEstimatedPosition();
  }

  /**
   * @return The field-relative velocity of the robot in meters per second.
   */
  @Logged
  public Translation2d velocity() {
    ChassisVelocities velocities = fieldRelativeChassisVelocities();
    return new Translation2d(velocities.vx, velocities.vy);
  }

  /**
   * @return The rotational acceleration of the robot chassis.
   */
  @Logged
  public Translation2d rotationalAcceleration() {
    return new Translation2d(gyro.acceleration());
  }

  /**
   * @return The rotational velocity of the robot chassis in radians per second.
   */
  @Logged
  public double omega() {
    return fieldRelativeChassisVelocities().omega;
  }

  /**
   * @return A Pose3D of the estimated pose of the robot.
   */
  public Pose3d pose3d() {
    return new Pose3d(odometry.getEstimatedPosition());
  }

  /**
   * @return The currently-estimated field-relative yaw of the robot.
   */
  @Logged
  public Rotation2d heading() {
    return pose().getRotation();
  }

  /**
   * Return the gyro's heading (unaffected by vision and wheel odometry throughout a match).
   *
   * <p>This value is reset to odometry heading on each robot enable. Primarily used for
   * field-relative applications.
   *
   * @return The gyro heading, set after enable to be field-relative after odometry correction.
   */
  @Logged
  public Rotation2d gyroHeading() {
    return lastHeading;
  }

  /**
   * Resets the odometry to the specified pose.
   *
   * @param pose The pose to which to set the odometry.
   */
  public void resetOdometry(Pose2d pose) {
    odometry.resetPosition(lastHeading, lastPositions, pose);
    poseSet = true;
  }

  /**
   * Drives the robot based on a {@link InputStream} for field relative x y and omega velocities.
   *
   * @param vx A supplier for the velocity of the robot along the x axis (perpendicular to the
   *     alliance side).
   * @param vy A supplier for the velocity of the robot along the y axis (parallel to the alliance
   *     side).
   * @param vOmega A supplier for the angular velocity of the robot.
   * @return The driving command.
   */
  public Command drive(DoubleSupplier vx, DoubleSupplier vy, DoubleSupplier vOmega) {
    return run(co ->
            setChassisVelocities(
                new ChassisVelocities(vx.getAsDouble(), vy.getAsDouble(), vOmega.getAsDouble())
                    .toRobotRelative(heading().plus(allianceRotation())),
                ControlMode.CLOSED_LOOP_VELOCITY))
        .named("Drive");
  }

  /**
   * Drives the robot based on a {@link InputStream} for field relative x y and omega velocities.
   *
   * @param vx A supplier for the velocity of the robot along the x axis (perpendicular to the
   *     alliance side).
   * @param vy A supplier for the velocity of the robot along the y axis (parallel to the alliance
   *     side).
   * @param heading A supplier for the field relative heading of the robot.
   * @return The driving command.
   */
  public Command drive(DoubleSupplier vx, DoubleSupplier vy, Supplier<Rotation2d> heading) {
    return run(
            co -> {
              rotationController.reset();
              co.await(
                  drive(
                      vx,
                      vy,
                      () ->
                          rotationController.calculate(
                              heading().getRadians(), heading.get().getRadians())));
            })
        .named("Drive with given heading");
  }

  /**
   * Drives the robot based in a {@link InputStream} for field-relative x, y, and omega velocities.
   * Also adds a little extra translational velocity to move the robot to a certain desired position
   * if the driver is already attempting to move in that general direction. This command does not
   * assist in controlling the rotation of the robot.
   *
   * @param vx A supplier for the velocity of the robot along the x axis (perpendicular to the
   *     alliance side).
   * @param vy A supplier for the velocity of the robot along the y axis (parallel to the alliance
   *     side).
   * @param vOmega A supplier for the angular velocity of the robot.
   * @param target The target field-relative position for the robot, as a {@link Translation2d}.
   * @return The assisted driving command.
   */
  public Command assistedDrive(
      DoubleSupplier vx, DoubleSupplier vy, DoubleSupplier vOmega, Translation2d target) {
    return runRepeatedly(
            () -> {
              Vector<N2> driverVel = VecBuilder.fill(vx.getAsDouble(), vy.getAsDouble());
              Vector<N2> displacement = pose().getTranslation().minus(target).toVector();
              Vector<N2> perpDisplacement = displacement.projection(driverVel).minus(displacement);
              Vector<N2> result =
                  driverVel.plus(
                      perpDisplacement
                          .unit()
                          .times(translationController.calculate(perpDisplacement.norm(), 0)));
              setChassisVelocities(
                  Math.acos(driverVel.unit().dot(displacement.unit()))
                              < Assisted.DRIVING_THRESHOLD.in(Radians)
                          && !Double.isNaN(result.norm())
                      ? new ChassisVelocities(result.get(0), result.get(1), vOmega.getAsDouble())
                          .toRobotRelative(heading().plus(allianceRotation()))
                      : new ChassisVelocities(
                              vx.getAsDouble(), vy.getAsDouble(), vOmega.getAsDouble())
                          .toRobotRelative(heading().plus(allianceRotation())),
                  ControlMode.CLOSED_LOOP_VELOCITY);
            })
        .named("Assisted Drive");
  }

  /**
   * Drives the robot based in a {@link InputStream} for field relative x y and omega velocities.
   * Also adds a little translational velocity to move the robot to a certain desired position if
   * the driver is already attempting to move in that general direction. If the driver is not
   * currently attempting to rotate the robot, this command will also automatically rotate the robot
   * to a desired heading.
   *
   * @param vx A supplier for the velocity of the robot along the x axis (perpendicular to the
   *     alliance side).
   * @param vy A supplier for the velocity of the robot along the y axis (parallel to the alliance
   *     side).
   * @param vOmega A supplier for the angular velocity of the robot.
   * @param target The target field-relative position for the robot, as a {@link Pose2d}.
   * @return The assisted driving command.
   */
  public Command assistedDrive(
      DoubleSupplier vx, DoubleSupplier vy, DoubleSupplier vOmega, Pose2d target) {

    return run(
            co -> {
              co.fork(
                  assistedDrive(
                      vx,
                      vy,
                      () ->
                          Math.abs(target.getRotation().getRadians() - heading().getRadians())
                                  > Rotation.TOLERANCE.in(Radians)
                              ? rotationController.calculate(
                                  heading().minus(target.getRotation()).getRadians(), 0)
                              : vOmega.getAsDouble(),
                      target.getTranslation()));
              co.waitUntil(() -> vOmega.getAsDouble() > Assisted.ROTATING_THRESHOLD);
              co.await(assistedDrive(vx, vy, vOmega, target.getTranslation()));
            })
        .named("Assisted Drive");
  }

  /**
   * Drives the robot while facing a target pose.
   *
   * @param vx A supplier for the absolute x velocity of the robot.
   * @param vy A supplier for the absolute y velocity of the robot.
   * @param translation A supplier for the translation2d to face on the field.
   * @return A command to drive while facing a target.
   */
  public Command driveFacingTarget(
      DoubleSupplier vx, DoubleSupplier vy, Supplier<Translation2d> translation) {
    return drive(
        vx,
        vy,
        () -> translation.get().minus(pose().getTranslation()).getAngle().orElse(lastHeading));
  }

  /**
   * Checks whether the robot is at its rotational setpoint.
   *
   * @return Whether the rotation controller is at its setpoint.
   */
  @Logged
  public boolean atRotationalSetpoint() {
    return rotationController.atSetpoint();
  }

  /**
   * Checks whether the robot is facing towards a point on the field.
   *
   * @param target The field-relative point to check.
   * @return Whether the robot is facing the target closely enough.
   */
  public boolean isFacing(Translation2d target) {
    return Math.abs(
            gyro.rotation2d().getRadians()
                - target
                    .minus(pose().getTranslation())
                    .getAngle()
                    .get()
                    .getRadians()) // TODO: proper error handling
        < rotationController.getErrorTolerance();
  }

  /**
   * Checks whether the robot is at a certain field coordinate.
   *
   * @param position The target position.
   * @param tolerance The tolerance, above which the robot will not be considered to be "at" the
   *     target.
   * @return Whether the robot is at a target translation.
   */
  public boolean atTranslation(Translation2d position, Distance tolerance) {
    return pose().getTranslation().minus(position).getNorm() < tolerance.in(Meters);
  }

  /**
   * Checks whether the robot is at a certain rotation.
   *
   * @param rotation The target rotation.
   * @param tolerance The tolerance, above which the robot will not be considered to be "at" the
   *     rotation.
   * @return Whether the robot is at a target rotation.
   */
  public boolean atRotation(Rotation2d rotation, Angle tolerance) {
    return Math.abs(heading().minus(rotation).getRadians()) < tolerance.in(Radians);
  }

  /**
   * Checks whether the robot is at a certain pose.
   *
   * @param pose The target pose.
   * @param translationTolerance The translational tolerance.
   * @param rotationTolerance The rotational tolerance.
   * @return Whether the robot is at a target pose.
   */
  public boolean atPose(Pose2d pose, Distance translationTolerance, Angle rotationTolerance) {
    return atTranslation(pose.getTranslation(), translationTolerance)
        && atRotation(pose.getRotation(), rotationTolerance);
  }

  /**
   * Checks whether the robot is at a certain pose. Uses the DriveConstants tolerances.
   *
   * @param pose The target pose.
   * @return Whether the robot is at a target pose.
   */
  public boolean atPose(Pose2d pose) {
    return atPose(pose, Translation.TOLERANCE, Rotation.TOLERANCE);
  }

  /**
   * Sets the states of each swerve module using target velocities that the drivetrain will work to
   * reach with applied acceleration limits to ensure smooth and safe operation.
   *
   * @param desired The robot relative velocities the drivetrain will run at.
   * @param mode The control loop used to achieve those velocities.
   */
  public void setChassisVelocities(ChassisVelocities desired, ControlMode mode) {
    desiredVelocities = desired;
    ChassisVelocities velocities = prevVelocities;
    Vector<N2> currentVelocity = VecBuilder.fill(velocities.vx, velocities.vy);

    Vector<N2> deltaV = VecBuilder.fill(desired.vx, desired.vy).minus(currentVelocity);

    Vector<N2> limitedVelocity = currentVelocity.plus(skidAccelerationLimit(deltaV));
    // currentVelocity.plus(currentVelocity.norm() > 1e-6 ?
    // skidAccelerationLimit(desiredAcceleration) : desiredAcceleration);

    log("/Robot/drive/forward accel limit", skidAccelerationLimit(deltaV).norm());

    ChassisVelocities newVelocities =
        new ChassisVelocities(limitedVelocity.get(0), limitedVelocity.get(1), desired.omega);

    log(
        "/Robot/drive/changeInVelocities",
        newVelocities.minus(
            new ChassisVelocities(currentVelocity.get(0), currentVelocity.get(1), desired.omega)),
        ChassisVelocities.struct);

    SwerveModuleVelocity[] states = kinematics.toSwerveModuleVelocities(newVelocities);
    states = SwerveDriveKinematics.desaturateWheelVelocities(states, MAX_SPEED.in(MetersPerSecond));
    setModuleStates(
        kinematics.toSwerveModuleVelocities(
            kinematics.toChassisVelocities(states).discretize(PERIOD.in(Seconds))),
        mode);

    prevVelocities = newVelocities;
  }

  /**
   * Applies forward acceleration limiting to the desired acceleration based on the current
   * velocity. Limits the acceleration in the direction of the current velocity to prevent excessive
   * acceleration.
   *
   * @param desiredAccel The desired field-relative acceleration vector.
   * @return The adjusted acceleration vector after applying forward acceleration limits.
   */
  private Vector<N2> forwardAccelerationLimit(Vector<N2> deltaV) {
    Vector<N2> currVel =
        VecBuilder.fill(fieldRelativeChassisVelocities().vx, fieldRelativeChassisVelocities().vy);
    double limit =
        TUNABLE_MAX_ACCEL.get()
            * PERIOD.in(Seconds)
            * (1 - Math.min(1, currVel.norm() / MAX_SPEED.in(MetersPerSecond)));
    log("/Robot/drive/accel limit", limit);
    Vector<N2> proj = deltaV.projection(currVel);
    if (proj.norm() > limit && proj.dot(currVel) > 0) {
      Vector<N2> parallel = proj.unit().times(limit);
      Vector<N2> perpendicular = deltaV.minus(proj);
      return parallel.plus(perpendicular);
    }
    return deltaV;
  }

  /**
   * Applies skid acceleration limiting based on the maximum allowed skid acceleration. Ensures that
   * the acceleration does not exceed the skid limit to prevent skidding.
   *
   * @param desiredAccel The desired field-relative acceleration vector.
   * @return The adjusted acceleration vector after applying skid acceleration limits.
   */
  private Vector<N2> skidAccelerationLimit(Vector<N2> deltaV) {
    return deltaV.norm() == 0
        ? deltaV
        : deltaV
            .unit()
            .times(Math.min(deltaV.norm(), TUNABLE_MAX_SKID_ACCEL.get() * PERIOD.in(Seconds)));
  }

  /**
   * Sets the states of each of the swerve modules.
   *
   * @param desiredStates The desired SwerveModule states.
   * @param mode The method to use when controlling the drive motor.
   */
  public void setModuleStates(SwerveModuleVelocity[] desiredStates, ControlMode mode) {
    if (desiredStates.length != modules.size()) {
      throw new IllegalArgumentException("desiredStates must have the same length as modules");
    }

    for (int i = 0; i < modules.size(); i++) {
      modules.get(i).updateSetpoint(desiredStates[i], mode);
    }
  }

  /**
   * Command factory that automatically path-follows, in a straight line, to a position on the
   * field.
   *
   * @param target The pose to reach.
   * @return The command to run the control loop until the pose is reached.
   */
  public Command driveTo(Supplier<Pose2d> target) {
    return run(
            co -> {
              while (!atPose(target.get(), Translation.TOLERANCE, Rotation.TOLERANCE)) {
                Pose2d targetPose = target.get();
                Pose2d pose = pose();
                Vector<N3> difference =
                    VecBuilder.fill(
                        pose.getX() - targetPose.getX(),
                        pose.getY() - targetPose.getY(),
                        MathUtil.angleModulus(
                                pose.getRotation().getRadians()
                                    - targetPose.getRotation().getRadians())
                            * RADIUS.in(Meters));
                double out = translationController.calculate(difference.norm(), 0);
                Vector<N3> velocities = difference.unit().times(out);
                log("/Robot/drive/driveTo goal", targetPose, Pose2d.struct);
                setChassisVelocities(
                    new ChassisVelocities(
                            velocities.get(0),
                            velocities.get(1),
                            velocities.get(2) / RADIUS.in(Meters))
                        .toRobotRelative(pose().getRotation()),
                    ControlMode.CLOSED_LOOP_VELOCITY);
                co.yield();
              }

              co.await(stop());
            })
        .named("Drive to pose");
  }

  /**
   * Command factory that automatically path-follows, in a straight line, to a position on the
   * field.
   *
   * @param goal The pose to reach.
   * @return The command to run the control loop until the pose is reached.
   */
  public Command driveTo(Pose2d goal) {
    return driveTo(() -> goal);
  }

  /** Returns the position of each module in radians. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules.get(i).drivePosition() / WHEEL_RADIUS.in(Meters);
    }
    return values;
  }

  /**
   * @return If the robot is skidding.
   */
  @Logged
  public boolean isSkidding() {
    DoubleSummaryStatistics diffs =
        Arrays.stream(moduleStates())
            .mapToDouble(s ->
                FieldConstants.fromPolarCoords(s.velocity, s.angle)
                    .minus(
                        VecBuilder.fill(
                            robotRelativeChassisVelocities().vx,
                            robotRelativeChassisVelocities().vy))
                    .norm())
            .summaryStatistics();
    return diffs.getMax() - diffs.getMin() > Skid.THRESHOLD.in(MetersPerSecond);
  }

  /**
   * @return If the robot is colliding.
   */
  @Logged
  public boolean isColliding() {
    return gyro.acceleration().norm() > MAX_ACCEL.in(MetersPerSecondPerSecond) * 2;
  }

  /**
   * Checks whether any module is stalling.
   *
   * @return If any module is stalling.
   */
  @Logged
  public boolean isStalling() {
    return Arrays.stream(modulesStalling)
        .map(bs -> bs.getAsBoolean())
        .reduce(false, (a, b) -> a || b);
  }

  /** Resets all drive encoders to read a position of 0. */
  public void resetEncoders() {
    modules.forEach(ModuleIO::resetEncoders);
  }

  private void resetHeading(Rotation2d heading) {
    gyro.reset(heading);
    simRotation = heading;
    lastHeading = heading;
    odometry.resetPosition(heading, lastPositions, new Pose2d(pose().getTranslation(), heading));
  }

  /** Zeroes the heading of the robot. */
  public Command zeroHeading() {
    return run(co -> resetHeading(allianceRotation())).named("zero heading");
  }

  /** Sets the gyro reading of the robot to a specified rotation. */
  public Command resetGyro(Rotation2d rotation) {
    return run(co -> resetHeading(rotation)).named("gyro reset");
  }

  /** Returns the module states. */
  @Logged
  public SwerveModuleVelocity[] moduleStates() {
    SwerveModuleVelocity[] states = new SwerveModuleVelocity[modules.size()];
    for (int i = 0; i < modules.size(); i++) {
      states[i] = modules.get(i).state();
    }
    return states;
  }

  /** Returns the module states. */
  @Logged
  public SwerveModuleVelocity[] moduleSetpoints() {
    SwerveModuleVelocity[] states = new SwerveModuleVelocity[modules.size()];
    for (int i = 0; i < modules.size(); i++) {
      states[i] = modules.get(i).desiredState();
    }
    return states;
  }

  /** Returns the module positions. */
  @Logged
  public SwerveModulePosition[] modulePositions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[modules.size()];
    for (int i = 0; i < modules.size(); i++) {
      positions[i] = modules.get(i).position();
    }
    return positions;
  }

  @Logged
  public ChassisVelocities desiredVelocities() {
    return desiredVelocities;
  }

  /** Returns the robot-relative chassis velocities. */
  public ChassisVelocities robotRelativeChassisVelocities() {
    return kinematics.toChassisVelocities(moduleStates());
  }

  /** Returns the field-relative chassis velocities. */
  public ChassisVelocities fieldRelativeChassisVelocities() {
    return robotRelativeChassisVelocities().toFieldRelative(heading());
  }

  /**
   * Drives the robot to a Choreo {@link SwerveSample}.
   *
   * @param sample The SwerveSample to drive the robot to.
   * @param rotation A goal rotation to drive to.
   */
  public void goToSample(SwerveSample sample, Rotation2d rotation) {
    Vector<N2> displacement =
        pose().getTranslation().minus(sample.getPose().getTranslation()).toVector();

    Vector<N2> result =
        VecBuilder.fill(sample.vx, sample.vy)
            .plus(
                displacement.norm() > 1e-4
                    ? displacement
                        .unit()
                        .times(translationController.calculate(displacement.norm(), 0))
                    : displacement.times(0));

    if (Double.isNaN(result.norm())) {
      FaultLogger.report(
          "Alignment interference",
          "Assisted Drive and Pathfinding are interfering with each other, causing a NaN result speed.\nSpeed defaulted to zero.",
          FaultType.WARNING);
      result = VecBuilder.fill(0, 0);
    }

    setChassisVelocities(
        new ChassisVelocities(
                result.get(0),
                result.get(1),
                rotationController.calculate(heading().minus(rotation).getRadians(), 0))
            .toRobotRelative(heading()),
        DRIVE_MODE);
  }

  /**
   * Updates pose estimate based on vision-provided {@link EstimatedRobotPose}s.
   *
   * @param poses The pose estimates based on vision data.
   */
  public void updateEstimates(PoseEstimate... poses) {
    Pose3d[] loggedEstimates = new Pose3d[poses.length];
    for (int i = 0; i < poses.length; i++) {
      loggedEstimates[i] = poses[i].estimatedPose().estimatedPose;
      odometry.addVisionMeasurement(
          poses[i].estimatedPose().estimatedPose.toPose2d(),
          poses[i].estimatedPose().timestampSeconds,
          poses[i].standardDev());
      field2d
          .getObject("Cam " + i + " Est Pose")
          .setPose(poses[i].estimatedPose().estimatedPose.toPose2d());
    }
    log("/Robot/drive/estimated poses", loggedEstimates, Pose3d.struct);
  }

  /** Periodically called through sideload callbacks in scheduler */
  public void periodic() {
    // update our heading in reality / sim
    Tracer.startTrace("drive periodic");
    if (Robot.isReal()) {
      LOCK.lock();
      try {
        double[] timestamps = modules.get(2).timestamps();

        // get the positions of all modules at a given timestamp
        // [[module0 odometry], [module1 odometry], ...]
        SwerveModulePosition[][] allPositions = {
          modules.get(0).odometryData(),
          modules.get(1).odometryData(),
          modules.get(2).odometryData(),
          modules.get(3).odometryData(),
        };
        double[][] allGyro = gyro.odometryData();

        SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
        Rotation2d angle;
        for (int i = 0; i < timestamps.length; i++) {
          for (int m = 0; m < modules.size(); m++) {
            modulePositions[m] = allPositions[m][i];
          }

          angle = Rotation2d.fromRotations(allGyro[0][i]);
          odometry.updateWithTime(timestamps[i], angle, modulePositions);
          lastPositions = modulePositions;
          lastHeading = angle;
        }
      } catch (RuntimeException e) {
        e.printStackTrace();
      } finally {
        LOCK.unlock();
      }
    } else {
      odometry.update(simRotation, modulePositions());
      lastPositions = modulePositions();
    }

    Optional<Alliance> current = MatchState.getAlliance();
    if ((RobotState.isDisabled() || (headingAlliance.isEmpty() && !poseSet))
        && current.isPresent()
        && !current.equals(headingAlliance)) {
      resetHeading(allianceRotation());
      headingAlliance = current;
    }

    gyro.periodic();

    // update our simulated field poses
    field2d.setRobotPose(pose());

    for (int i = 0; i < modules2d.length; i++) {
      var module = modules.get(i);
      var transform = new Transform2d(MODULE_OFFSET[i], module.position().angle);
      modules2d[i].setPose(pose().transformBy(transform));
    }

    if (TUNING) {
      translationController.updateTunable();
      rotationController.updateTunable();
    }

    Tracer.endTrace();
  }

  /** Called periodically by Robot.java's simulationPeriodic */
  public void simulationPeriodic() {
    simRotation =
        simRotation.rotateBy(
            Rotation2d.fromRadians(
                Double.isNaN(robotRelativeChassisVelocities().omega)
                    ? 0
                    : robotRelativeChassisVelocities().omega * PERIOD.in(Seconds)));
  }

  /** Stops the drivetrain. */
  public Command stop() {
    return runRepeatedly(() -> setChassisVelocities(new ChassisVelocities(), DRIVE_MODE))
        .named("stop");
  }

  /** Sets the drivetrain to an "X" configuration, preventing movement. */
  public Command lock() {
    var front = new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45));
    var back = new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-45));
    return runRepeatedly(() ->
            setModuleStates(
                new SwerveModuleVelocity[] {front, back, back, front},
                ControlMode.OPEN_LOOP_VELOCITY))
        .named("X-lock");
  }

  /**
   * Factory for our drive systems check.
   *
   * <p>Checks for properly functioning movement and speed / heading measurements.
   *
   * @return The test to run.
   */
  public Command systemsCheck() {
    Command[] speedChecks =
        modules.stream()
            .map(m ->
                FaultLogger.reportTrue(
                    () -> m.state().velocity * Math.signum(m.position().angle.getCos()) > 1,
                    "Drive Syst Check " + m.name() + " Module Speed",
                    () -> "expected: >= 1; actual: " + m.state().velocity))
            .toArray(Command[]::new);

    Command[] atAngle =
        modules.stream()
            .map(m ->
                FaultLogger.reportEquals(
                    "Drive Syst Check " + m.name() + " Module Angle (degrees)",
                    () -> 45,
                    () -> UnitConversions.radiansToDegrees(atan(m.position().angle.getTan())),
                    1))
            .toArray(Command[]::new);

    return run(
            co -> {
              setChassisVelocities(new ChassisVelocities(1, 1, 0), ControlMode.OPEN_LOOP_VELOCITY);
              co.wait(Seconds.of(0.75));
              co.awaitAll(speedChecks);
              co.awaitAll(atAngle);
            })
        .named("Drive System Check");
  }

  @Override
  public Scheduler getRegisteredScheduler() {
    return scheduler;
  }

  @Override
  public void close() throws Exception {
    frontLeft.close();
    frontRight.close();
    rearLeft.close();
    rearRight.close();
    gyro.close();
  }
}
