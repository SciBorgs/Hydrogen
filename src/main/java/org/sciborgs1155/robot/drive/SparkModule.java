package org.sciborgs1155.robot.drive;

import static org.sciborgs1155.lib.FaultLogger.*;
import static org.sciborgs1155.robot.Constants.DRIVE_CANPORT;
import static org.sciborgs1155.robot.drive.DriveConstants.ModuleConstants.COUPLING_RATIO;
import static org.wpilib.telemetry.Telemetry.log;
import static org.wpilib.units.Units.*;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.util.Signal;
import java.util.Queue;
import java.util.Set;
import org.sciborgs1155.lib.SparkUtils;
import org.sciborgs1155.lib.SparkUtils.Data;
import org.sciborgs1155.lib.SparkUtils.Sensor;
import org.sciborgs1155.robot.drive.DriveConstants.ControlMode;
import org.sciborgs1155.robot.drive.DriveConstants.FFConstants;
import org.sciborgs1155.robot.drive.DriveConstants.ModuleConstants.Driving;
import org.sciborgs1155.robot.drive.DriveConstants.ModuleConstants.Turning;
import org.sciborgs1155.robot.drive.DriveConstants.PIDConstants;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

public class SparkModule implements ModuleIO {
  private final SparkFlex driveMotor; // NEO Vortex
  private final SparkFlexConfig driveMotorConfig;
  private final SparkMax turnMotor; // NEO 550
  private final SparkMaxConfig turnMotorConfig;

  private final RelativeEncoder driveEncoder;
  private final SparkAbsoluteEncoder turningEncoder;

  private final SparkClosedLoopController drivePID;
  private final SparkClosedLoopController turnPID;

  private final OdometryThread odometryThread;
  private final Queue<Double> position;
  private final Queue<Double> rotation;
  private final Queue<Double> timestamp;

  private final SimpleMotorFeedforward driveFF;

  private final Rotation2d angularOffset;

  private Signal<Double> lastPosition;
  private Signal<Double> lastVelocity;
  private Rotation2d lastRotation;

  @Logged private SwerveModuleVelocity setpoint = new SwerveModuleVelocity();

  private final String name;

  /** Creates a new `SparkModule` */
  public SparkModule(
      int drivePort,
      int turnPort,
      Rotation2d angularOffset,
      FFConstants driveFFConstants,
      FFConstants turnFFConstants,
      PIDConstants turnFBConstants,
      String name,
      boolean invert) {
    // Drive Motor

    driveMotor = new SparkFlex(DRIVE_CANPORT, drivePort, MotorType.kBrushless);
    driveEncoder = driveMotor.getEncoder();
    drivePID = driveMotor.getClosedLoopController();
    driveFF =
        new SimpleMotorFeedforward(
            driveFFConstants.kS(), driveFFConstants.kV(), driveFFConstants.kA());
    driveMotorConfig = new SparkFlexConfig();

    check(
        driveMotor,
        driveMotor.configure(
            driveMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters));

    driveMotorConfig.apply(
        driveMotorConfig
            .closedLoop
            .pid(Driving.PID.P, Driving.PID.I, Driving.PID.D)
            .feedbackSensor(FeedbackSensor.kAbsoluteEncoder));

    driveMotorConfig.apply(
        driveMotorConfig
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit((int) Driving.CURRENT_LIMIT.in(Amps)));

    driveMotorConfig.apply(
        driveMotorConfig.encoder.quadratureAverageDepth(16).quadratureMeasurementPeriod(32));

    driveMotorConfig.apply(
        SparkUtils.getSignalsConfigurationFrameStrategy(
            Set.of(Data.POSITION, Data.VELOCITY, Data.APPLIED_OUTPUT),
            Set.of(Sensor.INTEGRATED),
            false));

    check(
        driveMotor,
        driveMotor.configure(
            driveMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters));

    // Turn Motor

    turnMotor = new SparkMax(DRIVE_CANPORT, turnPort, MotorType.kBrushless);
    turningEncoder = turnMotor.getAbsoluteEncoder();
    turnPID = turnMotor.getClosedLoopController();
    turnMotorConfig = new SparkMaxConfig();

    check(
        turnMotor,
        turnMotor.configure(
            turnMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters));

    turnMotorConfig.apply(
        turnMotorConfig
            .closedLoop
            .pid(turnFBConstants.kP(), turnFBConstants.kI(), turnFBConstants.kD())
            .positionWrappingEnabled(true)
            .positionWrappingInputRange(-Math.PI, Math.PI)
            .feedbackSensor(FeedbackSensor.kAbsoluteEncoder));

    turnMotorConfig.apply(
        turnMotorConfig
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit((int) Turning.SUPPLY_LIMIT.in(Amps)));

    turnMotorConfig.apply(turnMotorConfig.absoluteEncoder.inverted(invert));

    turnMotorConfig.apply(turnMotorConfig.absoluteEncoder.averageDepth(2));

    turnMotorConfig.apply(
        SparkUtils.getSignalsConfigurationFrameStrategy(
            Set.of(Data.POSITION, Data.VELOCITY, Data.APPLIED_OUTPUT),
            Set.of(Sensor.ABSOLUTE),
            false));

    check(
        turnMotor,
        turnMotor.configure(
            turnMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters));

    register(driveMotor);
    register(turnMotor);

    odometryThread = OdometryThread.getInstance();

    position =
        odometryThread.registerSignal(
            () -> driveEncoder.getPosition().get() * Driving.CONVERSION_FACTOR);
    rotation =
        odometryThread.registerSignal(() ->
            turningEncoder.getPosition().get()
                * Turning.CONVERSION_FACTOR
                * Turning.CONVERSION_FACTOR);

    timestamp = odometryThread.makeTimestampQueue();

    resetEncoders();

    this.angularOffset = angularOffset;
    this.name = name;
  }

  @Override
  public String name() {
    return name;
  }

  @Override
  public void setDriveVoltage(double voltage) {
    driveMotor.setVoltage(voltage);
    check(driveMotor);
    log("/Robot/drive/" + name + "/drive current", driveMotor.getOutputCurrent().get());
  }

  @Override
  public void setTurnVoltage(double voltage) {
    turnMotor.setVoltage(voltage);
    check(turnMotor);
    log("/Robot/drive/" + name + "/turn current", turnMotor.getOutputCurrent().get());
  }

  @Override
  public double drivePosition() {
    lastPosition = SparkUtils.wrapCall(driveMotor, driveEncoder.getPosition()).orElse(lastPosition);
    // account for rotation of turn motor on rotation of drive motor
    return lastPosition.get()
        - turningEncoder.getPosition().get() * Turning.CONVERSION_FACTOR * COUPLING_RATIO;
  }

  @Override
  public double driveVelocity() {
    lastVelocity = SparkUtils.wrapCall(driveMotor, driveEncoder.getVelocity()).orElse(lastVelocity);
    return lastVelocity.get();
  }

  @Override
  public Rotation2d rotation() {
    lastRotation =
        SparkUtils.wrapCall(
                turnMotor,
                Rotation2d.fromRadians(
                        turningEncoder.getPosition().get() * Turning.CONVERSION_FACTOR)
                    .minus(angularOffset))
            .orElse(lastRotation);
    return lastRotation;
  }

  @Override
  public SwerveModuleVelocity state() {
    return new SwerveModuleVelocity(driveVelocity(), rotation());
  }

  @Override
  public SwerveModulePosition position() {
    return new SwerveModulePosition(drivePosition(), rotation());
  }

  @Override
  public SwerveModuleVelocity desiredState() {
    return setpoint;
  }

  @Override
  public void resetEncoders() {
    driveEncoder.setPosition(0);
  }

  @Override
  public void setDriveSetpoint(double velocity) {
    drivePID.setSetpoint(
        velocity, ControlType.kVelocity, ClosedLoopSlot.kSlot0, driveFF.calculate(velocity));
  }

  @Override
  public void setTurnSetpoint(Rotation2d angle) {
    turnPID.setSetpoint(angle.getRadians(), ControlType.kPosition);
  }

  @Override
  public void updateSetpoint(SwerveModuleVelocity setpoint, ControlMode mode) {
    SwerveModuleVelocity refined = setpoint.optimize(rotation()).cosineScale(rotation());

    if (mode == ControlMode.OPEN_LOOP_VELOCITY) {
      setDriveVoltage(driveFF.calculate(refined.velocity));
    } else {
      setDriveSetpoint(refined.velocity);
    }

    setTurnSetpoint(refined.angle);
    this.setpoint = refined;
  }

  @Override
  public void updateInputsDrive(Rotation2d angle, double voltage) {
    setDriveVoltage(voltage);
    setTurnSetpoint(angle);
    this.setpoint.angle = angle;
  }

  @Override
  public void updateInputsTurn(double voltage) {
    setDriveVoltage(0.0);
    setTurnVoltage(voltage);
  }

  @Override
  public double[][] moduleOdometryData() {
    Drive.LOCK.lock();
    try {
      return new double[][] {
        position.stream().mapToDouble((Double d) -> d).toArray(),
        rotation.stream().mapToDouble((Double d) -> d).toArray(),
        timestamp.stream().mapToDouble((Double d) -> d).toArray()
      };
    } finally {
      Drive.LOCK.unlock();
    }
  }

  @Override
  public SwerveModulePosition[] odometryData() {
    SwerveModulePosition[] positions = new SwerveModulePosition[20];
    Drive.LOCK.lock();
    try {
      var data = moduleOdometryData();

      for (int i = 0; i < data[0].length; i++) {
        positions[i] = new SwerveModulePosition(data[0][i], Rotation2d.fromRotations(data[1][i]));
      }

      position.clear();
      rotation.clear();
      timestamp.clear();
    } finally {
      Drive.LOCK.unlock();
    }
    return positions;
  }

  @Override
  public double[] timestamps() {
    return moduleOdometryData()[2];
  }

  @Override
  public void close() {
    driveMotor.close();
    turnMotor.close();
  }
}
