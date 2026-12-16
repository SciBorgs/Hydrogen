package org.sciborgs1155.lib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.sciborgs1155.lib.UnitTestingUtil.setupTests;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import java.util.Set;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.sciborgs1155.lib.SparkUtils.Data;
import org.sciborgs1155.lib.SparkUtils.Sensor;

final class SparkUtilsTest {

  @BeforeEach
  void setup() {
    setupTests();
  }

  @Test
  void configure() {
    SparkFlex motor = new SparkFlex(1, MotorType.kBrushless);
    SparkFlexConfig config = new SparkFlexConfig();

    motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
    config.apply(
        SparkUtils.getSignalsConfigurationFrameStrategy(
            Set.of(Data.POSITION, Data.VELOCITY, Data.APPLIED_OUTPUT),
            Set.of(Sensor.INTEGRATED),
            false));
    config.apply(config.idleMode(IdleMode.kBrake).smartCurrentLimit(30));

    config.apply(
        config
            .encoder
            .positionConversionFactor(0.5)
            .velocityConversionFactor(0.25)
            .quadratureMeasurementPeriod(8)
            .quadratureAverageDepth(2));

    motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);

    assertEquals(IdleMode.kBrake, motor.configAccessor.getIdleMode());
    assertEquals(0.5, motor.configAccessor.encoder.getPositionConversionFactor());
    assertEquals(0.25, motor.configAccessor.encoder.getVelocityConversionFactor());
    assertEquals(8, motor.configAccessor.encoder.getquadratureMeasurementPeriod());
    assertEquals(2, motor.configAccessor.encoder.getquadratureAverageDepth());

    motor.close();
  }
}
