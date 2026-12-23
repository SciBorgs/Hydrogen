package org.sciborgs1155.robot.drive;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N2;

/** GyroIO implementation for nonexistent gyro */
public class NoGyro implements GyroIO {
  private final Rotation3d rotation = new Rotation3d();

  @Override
  public void close() throws Exception {}

  @Override
  public double rate() {
    return 0;
  }

  @Override
  public Rotation3d rotation3d() {
    return rotation;
  }

  @Override
  public double[][] odometryData() {
    return new double[20][20];
  }

  @Override
  public Vector<N2> acceleration() {
    return VecBuilder.fill(0, 0);
  }

  @Override
  public double alpha() {
    return 0;
  }

  @Override
  public void reset(Rotation2d heading) {}

  @Override
  public void periodic() {}
}
