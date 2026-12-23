package org.sciborgs1155.robot.intake;

import static edu.wpi.first.units.Units.Amps;
import static org.sciborgs1155.robot.Ports.Intake.*;
import static org.sciborgs1155.robot.intake.IntakeConstants.CURRENT_LIMIT;
import static org.sciborgs1155.robot.intake.IntakeConstants.INTAKE_POWER;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.sciborgs1155.lib.SimpleMotor;
import org.sciborgs1155.robot.Robot;

public class Intake extends SubsystemBase implements AutoCloseable {

    // hardware init
    private final SimpleMotor hardware;

    public Intake(SimpleMotor hardware) {
        this.hardware = hardware;
        setDefaultCommand(stop());
    }

    /**
     * @return real intake if intake is real, sim if no arm sim
     */
    public static Intake create() {
        return Robot.isReal() ? new Intake(realMotor()) : none();
    }

    /**
     * @return simple motor for rollers
     */
    private static SimpleMotor realMotor() {
        final TalonFX motor = new TalonFX(INTAKE_MOTOR);
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.CurrentLimits.StatorCurrentLimit = ((int) CURRENT_LIMIT.in(Amps));
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        motor.getConfigurator().apply(config);

        return SimpleMotor.talon(motor, config);
    }

    /**
     * @return create new intake without hardware
     */
    public static Intake none() {
        return new Intake(SimpleMotor.none());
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