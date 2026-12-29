package org.sciborgs1155.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Meters;

import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;

class FieldConstantsTest {
  @Test
  void testInField() {
    // test points in of the four quadrants of the field
    assertTrue(FieldConstants.inField(new Pose3d(1, 1, 0, new Rotation3d())));
    assertTrue(FieldConstants.inField(new Pose3d(-1, 1, 0, new Rotation3d())));
    assertTrue(FieldConstants.inField(new Pose3d(-1, -1, 0, new Rotation3d())));
    assertTrue(FieldConstants.inField(new Pose3d(1, -1, 0, new Rotation3d())));

    // one point just outside the field boundary
    double outsideX = FieldConstants.LENGTH.in(Meters) / 2.0 + 0.1;
    assertFalse(FieldConstants.inField(new Pose3d(outsideX, 0, 0, new Rotation3d())));
  }

  @Test
  void allianceFromPoseTest() {
    assertEquals(Alliance.RED, FieldConstants.allianceFromPose(new Pose2d(-1, 0, Rotation2d.ZERO)));
    assertEquals(Alliance.BLUE, FieldConstants.allianceFromPose(new Pose2d(1, 0, Rotation2d.ZERO)));
  }
}
