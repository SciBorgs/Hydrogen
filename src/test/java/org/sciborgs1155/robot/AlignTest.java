// package org.sciborgs1155.robot;

// import static org.wpilib.units.Units.Meters;
// import static org.wpilib.units.Units.Radians;
// import static org.wpilib.units.Units.Seconds;
// import static org.junit.jupiter.api.Assertions.assertEquals;
// import static org.sciborgs1155.lib.UnitTestingUtil.reset;
// import static org.sciborgs1155.lib.UnitTestingUtil.runToCompletion;
// import static org.sciborgs1155.lib.UnitTestingUtil.setupTests;

// import org.wpilib.hardware.hal.AllianceStationID;
// import org.wpilib.math.geometry.Pose2d;
// import org.wpilib.math.geometry.Rotation2d;
// import org.wpilib.simulation.DriverStationSim;
// import org.junit.jupiter.api.AfterEach;
// import org.junit.jupiter.api.BeforeEach;
// import org.junit.jupiter.api.Test;
// import org.sciborgs1155.robot.commands.Alignment;
// import org.sciborgs1155.robot.drive.Drive;
// import org.sciborgs1155.robot.drive.DriveConstants.Rotation;
// import org.sciborgs1155.robot.drive.DriveConstants.Translation;

// class AlignTest {
//   private Drive drive;
//   private Alignment align;

//   @BeforeEach
//   void setup() {
//     setupTests();
//     drive = Drive.create();
//     drive.resetEncoders();
//     drive.resetOdometry(Pose2d.ZERO);
//     align = new Alignment(drive);
//     DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
//     DriverStationSim.notifyNewData();
//   }

//   @AfterEach
//   void destroy() throws Exception {
//     reset(drive);
//   }

//   /** Tests whether the obstacle-avoiding pathing works correctly. */
//   @Test
//   void pathfindTest() throws Exception {
//     Pose2d pose = new Pose2d(Meters.of(1), Meters.of(1), Rotation2d.ZERO);
//     // Make and run the pathfinding command
//     runToCompletion(align.alignTo(() -> pose).withTimeout(Seconds.of(20)));

//     // Assert the command works
//     assertEquals(pose.getX(), drive.pose().getX(), Translation.TOLERANCE.in(Meters));
//     assertEquals(pose.getY(), drive.pose().getY(), Translation.TOLERANCE.in(Meters));
//     assertEquals(
//         0,
//         pose.getRotation().minus(drive.pose().getRotation()).getRadians(),
//         Rotation.TOLERANCE.in(Radians));
//   }
// }
