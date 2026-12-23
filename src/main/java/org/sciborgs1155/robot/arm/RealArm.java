package org.sciborgs1155.robot.arm;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;


import org.sciborgs1155.lib.FaultLogger;
import org.sciborgs1155.lib.TalonUtils;
import org.sciborgs1155.robot.Ports;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

public class RealArm implements ArmIO {
    public final TalonFX motor;
    private final TalonFXConfiguration config;

    public RealArm() {
        motor = new TalonFX(Ports.intake.ARM_PIVOT, Ports.intake.CANBUS);

        config = new TalonFXConfiguration();

        config.CurrentLimits.StatorCurrentLimit = ArmConstants.STATOR_LIMIT.in(Amps);
        config.CurrentLimits.SupplyCurrentLimit = ArmConstants.SUPPLY_LIMIT.in(Amps);
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.Feedback.SensorToMechanismRatio = ArmConstants.CANCODER_GEARING;

        motor.getConfigurator().apply(config);

        TalonUtils.addMotor(motor);
        FaultLogger.register(motor);
    }

    @Override
    public double position() {
        return motor.getPosition().getValue().in(Radians);
    }

    @Override
    public void setVoltage(double v) {
        motor.setVoltage(v);
    }

    @Override
    public double velocity() {
        return motor.getVelocity().getValue().in(RadiansPerSecond);
    }

    @Override
    public void close() {}
}