package org.sciborgs1155.lib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.sciborgs1155.lib.UnitTestingUtil.*;

import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

final class SimpleMotorTest {
  @Test
  void test() throws Exception {
    setupTests();
    Scheduler scheduler = Scheduler.createIndependentScheduler();
    DCMotorSim motor =
        new DCMotorSim(Models.angularPositionFromSysId(1, 0.3), DCMotor.getKrakenX60(1));

    assertEquals(0, motor.getAngularAcceleration());

    SimpleMotor sm = new SimpleMotor(motor::setInput, motor::setInputVoltage, () -> {});
    scheduler.schedule(
        Command.noRequirements(
                co -> {
                  while (true) {
                    motor.update(0.02);
                    co.yield();
                  }
                })
            .named("Update motor simulation"));

    sm.set(0.5);
    assertEquals(0.5, motor.getInput().get(0, 0));

    fastForward(scheduler);
    assertEquals(0.5, motor.getAngularVelocity(), 2e-3);

    sm.set(-0.5);

    fastForward(scheduler);
    assertEquals(-0.5, motor.getAngularVelocity(), 2e-3);

    reset();
  }
}
