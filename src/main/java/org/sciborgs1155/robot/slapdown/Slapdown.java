package org.sciborgs1155.robot.slapdown;

import static edu.wpi.first.units.Units.Amps;
import static org.sciborgs1155.robot.Ports.Intake.*;
import static org.sciborgs1155.robot.slapdown.SlapdownConstants.CURRENT_LIMIT;
import static org.sciborgs1155.robot.slapdown.SlapdownConstants.INTAKE_POWER;

import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.sciborgs1155.lib.SimpleMotor;
import org.sciborgs1155.robot.Robot;
import static org.sciborgs1155.robot.Ports.Intake.*;

public class Slapdown extends SubsystemBase implements AutoCloseable {

  // hardware init
  private final SimpleMotor hardware;

  public Slapdown(SimpleMotor hardware) {
    this.hardware = hardware;
    setDefaultCommand(stop());
  }

  /**
   * @return real intake if intake is real, sim if no arm sim
   */
  public static Slapdown create() {
    return Robot.isReal() ? new Slapdown(realMotor()) : none();
  }

  /**
   * @return simple motor for rollers
   */
  private static SimpleMotor realMotor() {
    final SparkFlex motor = new SparkFlex(INTAKE_MOTOR, SparkLowLevel.MotorType.kBrushless);
    SparkFlexConfig config = new SparkFlexConfig();
    config.smartCurrentLimit((int) CURRENT_LIMIT.in(Amps));
    config.idleMode(IdleMode.kBrake);

    config.inverted(false);

    return SimpleMotor.talon(motor, config);
  }

  /**
   * @return create new intake without hardware
   */
  public static Slapdown none() {
    return new Slapdown(SimpleMotor.none());
  }

  /**
   * @param power
   * @return start rolling rollers at power
   */
  public Command spin(double power) {
    return run(() -> hardware.set(power));
  }

  /**
   * @return make intake motors spin for outake
   */
  public Command intake() {
    return spin(INTAKE_POWER);
  }

  /**
   * @return make intake motors spin for intake
   */
  public Command outtake() {
    return spin(-INTAKE_POWER);
  }

  /**
   * @return stop motors
   */
  public Command stop() {
    return spin(0);
  }

  /** close hardware */
  @Override
  public void close() throws Exception {
    hardware.close();
  }
}