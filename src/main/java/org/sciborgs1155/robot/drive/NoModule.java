package org.sciborgs1155.robot.drive;

import org.sciborgs1155.robot.drive.DriveConstants.ControlMode;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

public class NoModule implements ModuleIO {
  @Override
  public String name() {
    return "NoModule";
  }

  @Override
  public void setDriveVoltage(double voltage) {}

  @Override
  public void setTurnVoltage(double voltage) {}

  @Override
  public double drivePosition() {
    return 0;
  }

  @Override
  public double driveVelocity() {
    return 0;
  }

  @Override
  public Rotation2d rotation() {
    return Rotation2d.ZERO;
  }

  @Override
  public SwerveModuleVelocity state() {
    return new SwerveModuleVelocity();
  }

  @Override
  public SwerveModulePosition position() {
    return new SwerveModulePosition();
  }

  @Override
  public SwerveModuleVelocity desiredState() {
    return new SwerveModuleVelocity();
  }

  @Override
  public void resetEncoders() {}

  @Override
  public void setDriveSetpoint(double velocity) {}

  @Override
  public void setTurnSetpoint(Rotation2d angle) {}

  @Override
  public void updateSetpoint(SwerveModuleVelocity setpoint, ControlMode mode) {}

  @Override
  public void updateInputsDrive(Rotation2d angle, double voltage) {}

  @Override
  public void updateInputsTurn(double voltage) {}

  @Override
  public double[][] moduleOdometryData() {
    return new double[0][0];
  }

  @Override
  public SwerveModulePosition[] odometryData() {
    return new SwerveModulePosition[0];
  }

  @Override
  public double[] timestamps() {
    return new double[0];
  }

  @Override
  public void close() {}
}
