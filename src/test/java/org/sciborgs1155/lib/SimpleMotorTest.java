package org.sciborgs1155.lib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.sciborgs1155.lib.UnitTestingUtil.*;

import org.junit.jupiter.api.Test;
import org.wpilib.command2.Commands;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

final class SimpleMotorTest {
  @Test
  void test() throws Exception {
    setupTests();
    DCMotorSim motor =
        new DCMotorSim(Models.singleJointedArmFromSysId(1, 0.3), DCMotor.getKrakenX60(1));

    assertEquals(0, motor.getAngularAcceleration());

    SimpleMotor sm = new SimpleMotor(motor::setInput, motor::setInputVoltage, () -> {});
    run(Commands.run(() -> motor.update(0.02)));

    sm.set(0.5);
    assertEquals(0.5, motor.getInput().get(0, 0));

    fastForward();
    assertEquals(0.5, motor.getAngularVelocity(), 2e-3);

    sm.set(-0.5);

    fastForward();
    assertEquals(-0.5, motor.getAngularVelocity(), 2e-3);

    reset();
  }
}
