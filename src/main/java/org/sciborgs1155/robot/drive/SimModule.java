package org.sciborgs1155.robot.drive;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.sciborgs1155.robot.Constants;
import org.sciborgs1155.robot.drive.DriveConstants.ControlMode;
import org.sciborgs1155.robot.drive.DriveConstants.ModuleConstants.Driving;
import org.sciborgs1155.robot.drive.DriveConstants.ModuleConstants.Turning;

public class SimModule implements ModuleIO {
  private final DCMotorSim drive =
      new DCMotorSim(
          Models.singleJointedArmFromSysId(
              Driving.FRONT_LEFT_FF.kV(), Driving.FRONT_LEFT_FF.kA()), // TODO: might be evil?
          DCMotor.getKrakenX60(1));
  private final PIDController driveFeedback =
      new PIDController(Driving.PID.P, Driving.PID.I, Driving.PID.D);

  private final SimpleMotorFeedforward driveFF =
      new SimpleMotorFeedforward(
          Driving.FRONT_LEFT_FF.kS(), Driving.FRONT_LEFT_FF.kV(), Driving.FRONT_LEFT_FF.kA());

  private final DCMotorSim turn =
      new DCMotorSim(
          Models.singleJointedArmFromSysId(Turning.SIM.kV(), Turning.SIM.kA()), // TODO: might be evil?
          DCMotor.getKrakenX60(1));

  private final PIDController turnFeedback =
      new PIDController(
          Turning.FRONT_LEFT_PID.kP(), Turning.FRONT_LEFT_PID.kI(), Turning.FRONT_LEFT_PID.kD());

  private SwerveModuleVelocity setpoint = new SwerveModuleVelocity();

  private final String name;

  /**
   * Creates a new simulated swerve module.
   *
   * @param name The name of the module.
   */
  public SimModule(String name) {
    this.name = name;

    turnFeedback.enableContinuousInput(-Math.PI, Math.PI);
  }

  @Override
  public String name() {
    return name;
  }

  @Override
  public void setDriveVoltage(double voltage) {
    drive.setInputVoltage(voltage);
    drive.update(Constants.PERIOD.in(Seconds));
  }

  @Override
  public void setTurnVoltage(double voltage) {
    turn.setInputVoltage(voltage);
    turn.update(Constants.PERIOD.in(Seconds));
  }

  @Override
  public double drivePosition() {
    return drive.getAngularPosition();
  }

  @Override
  public double driveVelocity() {
    return drive.getAngularVelocity();
  }

  @Override
  public Rotation2d rotation() {
    return Rotation2d.fromRadians(turn.getAngularPosition());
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
    drive.setState(VecBuilder.fill(0, 0));
    turn.setState(VecBuilder.fill(0, 0));
  }

  @Override
  public void setDriveSetpoint(double velocity) {
    setDriveVoltage(
        driveFeedback.calculate(driveVelocity(), velocity) + driveFF.calculate(velocity));
  }

  @Override
  public void setTurnSetpoint(Rotation2d setpoint) {
    setTurnVoltage(turnFeedback.calculate(rotation().getRadians(), setpoint.getRadians()));
  }

  @Override
  public void updateSetpoint(SwerveModuleVelocity setpoint, ControlMode mode) {
    // Optimize the reference state to avoid spinning further than 90 degrees
    setpoint.optimize(rotation());
    // Scale setpoint by cos of turning error to reduce tread wear
    setpoint.cosineScale(rotation());

    if (mode == ControlMode.OPEN_LOOP_VELOCITY) {
      setDriveVoltage(driveFF.calculate(setpoint.velocity));
    } else {
      setDriveSetpoint(setpoint.velocity);
    }

    setTurnSetpoint(setpoint.angle);
    this.setpoint = setpoint;
  }

  @Override
  public void updateInputsDrive(Rotation2d angle, double voltage) {
    setpoint.angle = angle;

    double turnVolts = turnFeedback.calculate(rotation().getRadians(), setpoint.angle.getRadians());

    setDriveVoltage(voltage);
    setTurnVoltage(turnVolts);
  }

  @Override
  public void updateInputsTurn(double voltage) {}

  @Override
  public double[][] moduleOdometryData() {
    return new double[][] {};
  }

  @Override
  public SwerveModulePosition[] odometryData() {
    return new SwerveModulePosition[] {};
  }

  @Override
  public double[] timestamps() {
    return new double[] {};
  }

  @Override
  public void close() {}
}
