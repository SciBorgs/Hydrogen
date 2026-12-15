package org.sciborgs1155.lib;

import static org.wpilib.units.Units.RadiansPerSecondPerSecond;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.sciborgs1155.lib.UnitTestingUtil.*;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.LinearSystemId;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.command2.Commands;
import org.junit.jupiter.api.Test;

final class SimpleMotorTest {
  @Test
  void test() throws Exception {
    setupTests();
    DCMotorSim motor =
        new DCMotorSim(LinearSystemId.createDCMotorSystem(1, 0.3), DCMotor.getKrakenX60(1));

    assertEquals(0, motor.getAngularAcceleration().in(RadiansPerSecondPerSecond));

    SimpleMotor sm = new SimpleMotor(motor::setInput, motor::setInputVoltage, () -> {});
    run(Commands.run(() -> motor.update(0.02)));

    sm.set(0.5);
    assertEquals(0.5, motor.getInput().get(0, 0));

    fastForward();
    assertEquals(0.5, motor.getAngularVelocityRadPerSec(), 2e-3);

    sm.set(-0.5);

    fastForward();
    assertEquals(-0.5, motor.getAngularVelocityRadPerSec(), 2e-3);

    reset();
  }
}
