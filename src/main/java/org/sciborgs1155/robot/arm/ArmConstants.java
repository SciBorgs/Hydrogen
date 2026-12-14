package org.sciborgs1155.robot.arm; // will set non-zero #'s later

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Centimeters;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;

import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;

/** Constants for the {@link Arm} subsystem. */
public class ArmConstants {
  public static final double kP = 0;
  public static final double kI = 0;
  public static final double kD = 0;

  public static final double kS = 0;
  public static final double kV = 0;
  public static final double kA = 0;
  public static final double kG = 0;

  public static final Angle DEFAULT_ANGLE = Radians.of(0);

  public static final Angle INTAKE_ANGLE = Radians.of(0);
  public static final Angle PROCESSOR_OUTTAKE_ANGLE = DEFAULT_ANGLE;
  public static final Angle TROUGH_OUTTAKE_ANGLE = DEFAULT_ANGLE;
  public static final Angle ALGAE_INTAKE_ANGLE = Radians.of(0);

   public static final Angle CLIMB_INTAKE_ANGLE = Radians.of(0);
   public static final Angle CLIMB_FINAL_ANGLE = Radians.of(0);

  public static final Translation3d AXLE_FROM_CHASSIS = new Translation3d(0,0,0);

  public static final DCMotor GEARBOX = DCMotor.getKrakenX60(0);
  public static final double CANCODER_GEARING = 0;
  public static final double GEARING = 0;
  public static final double MOI = 0;

  public static final Distance ARM_LENGTH = Centimeters.of(0);

  /** Fully extended. */
  public static final Angle MIN_ANGLE = Radians.of(0);

  /** Fully retracted. */
  public static final Angle MAX_ANGLE = Radians.of(0);

  public static final Angle POSITION_TOLERANCE = Degrees.of(0);

  public static final AngularVelocity MAX_VELOCITY = RadiansPerSecond.of(0);
  public static final AngularAcceleration MAX_ACCEL = RadiansPerSecondPerSecond.of(0);

  public static final Current SUPPLY_LIMIT = Amps.of(0);
  public static final Current CLIMB_LIMIT = Amps.of(0);
  public static final Current STATOR_LIMIT = Amps.of(0);
}