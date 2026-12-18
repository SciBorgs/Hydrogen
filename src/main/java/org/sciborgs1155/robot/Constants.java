package org.sciborgs1155.robot;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.Alliance;
import org.sciborgs1155.robot.drive.DriveConstants;

/**
 * Constants is a globally accessible class for storing immutable values. Every value should be
 * <code>public static final</code>.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 *
 * @see Units
 */
public final class Constants {

  /** The current robot state, as in the type. Remember to update! */
  public static final RobotType ROBOT_TYPE = RobotType.FULL;

  /** States if we are in tuning mode. Ideally, keep it at false when not used. */
  public static final boolean TUNING = false;

  public static final Time PERIOD = Seconds.of(0.02); // roborio tickrate (s)
  public static final Time ODOMETRY_PERIOD = Seconds.of(1.0 / 100.0); // 10 ms (speedy!)
  public static final double DEADBAND = 0.2;
  public static final double MAX_RATE =
      DriveConstants.MAX_ACCEL.baseUnitMagnitude()
          / DriveConstants.MAX_ANGULAR_SPEED.baseUnitMagnitude();
  public static final double SLOW_SPEED_MULTIPLIER = 0.33;
  public static final double FULL_SPEED_MULTIPLIER = 1.0;

  // The name of seperate canivore, set to rio if no seperate canivore
  public static final CANPort DRIVE_CANPORT = CANPort.CAN_S0; 
  public static final CANBus DRIVE_CANIVORE = new CANBus(DRIVE_CANPORT); // "drivetrain"
  public static final CANPort PDH_CANPORT = CANPort.CAN_S0; // TODO: TEMPORARY

  // Prevents instantiation
  private Constants() {}

  // TODO: Modify as needed.
  /** Returns the robot's alliance. */
  public static Alliance alliance() {
    return MatchState.getAlliance().orElse(Alliance.BLUE);
  }

  /** Returns the rotation of the robot's alliance with respect to the origin. */
  public static Rotation2d allianceRotation() {
    return Rotation2d.fromRotations(alliance() == Alliance.BLUE ? 0 : 0.5);
  }

  /** Defines the various types the robot can be. Useful for only using select subsystems. */
  public enum RobotType {
    FULL,
    CHASSIS,
    NONE
  }

  // TODO: UPDATE ALL OF THESE VALUES.
  /** Describes physical properites of the robot. */
  public static final class Robot {
    public static final Mass MASS = Kilograms.of(25);
    public static final MomentOfInertia MOI = KilogramSquareMeters.of(0.2);

    private Robot() {}
  }
}
