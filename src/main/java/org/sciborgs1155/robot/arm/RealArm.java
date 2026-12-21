package org.sciborgs1155.robot.arm;

import static edu.wpi.first.units.Units.Amp;
import static edu.wpi.first.units.Units.Amps;

import javax.sound.sampled.Port;

import org.sciborgs1155.robot.Constants;
import org.sciborgs1155.robot.Ports;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;

public class RealArm implements ArmIO {
    public final TalonFX motor;
    private final TalonFXConfiguration config;

    public RealArm() {
        motor = new TalonFX(Ports.intake.ARM_PIVOT, Ports.intake.CANBUS);

        config = new TalonFXConfiguration();

        
        config.CurrentLimits.StatorCurrentLimit = ArmConstants.STATOR_LIMIT.in(Amps);
    }
}