package org.sciborgs1155.robot;

import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Seconds;
import static org.sciborgs1155.lib.UnitTestingUtil.*;
import static org.sciborgs1155.robot.arm.ArmConstants.MAX_ANGLE;
import static org.sciborgs1155.robot.arm.ArmConstants.MIN_ANGLE;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Disabled;
import org.junit.jupiter.api.RepeatedTest;
import org.junit.jupiter.api.Test;
import org.sciborgs1155.robot.arm.Arm;

import edu.wpi.first.units.measure.Angle;

/** Tests {@link Arm} subsystem with simulated hardware. Doesn't work :/ */
@Disabled
public class ArmTest {
  Arm arm;

  final double TOLERANCE = 0.1;

  @BeforeEach
  public void setup() {
    setupTests();
    arm = Arm.create();
  }

  @AfterEach
  public void destroy() throws Exception {
    reset(arm);
  }

  @Test
  public void fullExtension() throws Exception {
    arm.goTo(MIN_ANGLE);
    fastForward(Seconds.of(5));
    assertEquals(arm.position(), arm.positionSetpoint(), TOLERANCE);

    arm.goTo(MAX_ANGLE);
    fastForward(Seconds.of(5));
    assertEquals(arm.position(), arm.positionSetpoint(), TOLERANCE);
  }

  @RepeatedTest(5)
  public void randExtension() {
    Angle randomAngle = Radians.of(Math.random() * (MAX_ANGLE.minus(MIN_ANGLE).in(Radians))).plus(MIN_ANGLE);
    arm.goTo(randomAngle);

    fastForward(Seconds.of(5));
    assertEquals(arm.positionSetpoint(), arm.position(), TOLERANCE);
  }
}