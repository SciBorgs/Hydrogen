package org.sciborgs1155.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.sciborgs1155.lib.UnitTestingUtil.*;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Disabled;
import org.junit.jupiter.api.RepeatedTest;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.sciborgs1155.robot.drive.Drive;
import org.sciborgs1155.robot.drive.DriveConstants.ControlMode;
import org.sciborgs1155.robot.drive.DriveConstants.Translation;
import org.sciborgs1155.robot.drive.NoGyro;
import org.sciborgs1155.robot.drive.SimModule;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;

/** Swerve test. Currently incomplete and does nothing. */
class SwerveTest {
  private Scheduler scheduler;

  private static final double DELTA = 0.15;

  private Drive drive;

  @BeforeEach
  void setup() throws Exception {
    setupTests();
    scheduler = Scheduler.createIndependentScheduler();
    SimModule frontLeft = new SimModule("FL");
    SimModule frontRight = new SimModule("FR");
    SimModule rearLeft = new SimModule("RL");
    SimModule rearRight = new SimModule("RR");
    NoGyro gyro = new NoGyro();
    drive = new Drive(scheduler, gyro, frontLeft, frontRight, rearLeft, rearRight);
  }

  @AfterEach
  void destroy() throws Exception {
    reset(drive);
  }

  @Disabled
  @Test
  void systemCheck() {
    runToCompletion(scheduler, drive.systemsCheck());
  }

  // TODO: Un-disable once drive rotation2d wrapping is fixed
  @Disabled
  @RepeatedTest(5)
  void reachesRobotVelocity() {
    double xVelocitySetpoint = Math.random() * 2 * 2.265 - 2.265;
    double yVelocitySetpoint = Math.random() * 2 * 2.265 - 2.265;

    scheduler.schedule(
        drive.drive(() -> xVelocitySetpoint, () -> yVelocitySetpoint, () -> Rotation2d.ZERO));
    fastForward(scheduler, 500);

    ChassisVelocities chassisSpeed = drive.fieldRelativeChassisVelocities();

    // drive is alliance-relative, while fieldRelativeChassisVelocities() is field-relative, so it
    // needs to be rotated
    Translation2d expectedVelocity =
        new Translation2d(xVelocitySetpoint, yVelocitySetpoint)
            .rotateBy(Constants.allianceRotation());

    assertEquals(expectedVelocity.getX(), chassisSpeed.vx, DELTA);
    assertEquals(expectedVelocity.getY(), chassisSpeed.vy, DELTA);
  }

  @RepeatedTest(5)
  void reachesAngularVelocity() {
    double omegaRadiansPerSecond = Math.random() * 2 - 1;
    scheduler.schedule(
        drive
            .runRepeatedly(() ->
                drive.setChassisVelocities(
                    new ChassisVelocities(0, 0, omegaRadiansPerSecond),
                    ControlMode.CLOSED_LOOP_VELOCITY))
            .named("Go to angular velocity"));
    fastForward(scheduler);

    ChassisVelocities chassisSpeed = drive.robotRelativeChassisVelocities();
    assertEquals(omegaRadiansPerSecond, chassisSpeed.omega, DELTA);
  }

  @RepeatedTest(value = 5, failureThreshold = 1)
  void testModuleDistance() throws Exception {
    assertEquals(0, drive.pose().getX());
    assertEquals(0, drive.pose().getY());
    assertEquals(
        Constants.allianceRotation().getRadians(), drive.pose().getRotation().getRadians());
    double xVelocitySetpoint = Math.random() * 2 * 2.265 - 2.265;
    double yVelocitySetpoint = Math.random() * 2 * 2.265 - 2.265;

    String name = "test run " + Math.floor(Math.random() * 1000);

    Command c =
        drive
            .runRepeatedly(() ->
                drive.setChassisVelocities(
                    new ChassisVelocities(xVelocitySetpoint, yVelocitySetpoint, 0)
                        .toRobotRelative(drive.heading()),
                    ControlMode.CLOSED_LOOP_VELOCITY))
            .named(name);

    scheduler.schedule(c);

    double deltaT = 4;
    fastForward(scheduler, Seconds.of(deltaT));

    assertTrue(scheduler.isRunning(c));
    assertTrue(c.requirements().contains(drive));
    assertEquals(drive.getRegisteredScheduler(), scheduler);
    assertEquals(drive.getRunningCommands().get(0).name(), name);

    Pose2d pose = drive.pose();

    assertEquals(xVelocitySetpoint * deltaT, pose.getX(), DELTA * 4);
    assertEquals(yVelocitySetpoint * deltaT, pose.getY(), DELTA * 4);
  }

  @Disabled
  @RepeatedTest(20)
  void assistedDrivingTest() {
    Pose2d target =
        // new Pose2d(
        //     Math.random() * 10 + 2,
        //     Math.random() * 10 + 2,
        //     Rotation2d.fromRotations(Math.random()));
        new Pose2d(5, 5, Rotation2d.k180deg);

    Rotation2d offset = Rotation2d.fromRadians(/*Math.random() * 0.2 - 0.1*/ -0.05);
    Translation2d input =
        target.getTranslation().rotateBy(offset).div(target.getTranslation().getNorm());

    runToCompletion(
        scheduler,
        Command.noRequirements(
                co -> {
                  co.fork(drive.assistedDrive(input::getX, input::getY, () -> 0, target));
                  co.waitUntil(
                      () ->
                          target.getTranslation().minus(drive.pose().getTranslation()).getNorm()
                              < Translation.TOLERANCE.in(Meters),
                      Seconds.of(20));
                })
            .named("assisted drive test"));

    Translation2d velocities =
        new Translation2d(
            drive.fieldRelativeChassisVelocities().vx, drive.fieldRelativeChassisVelocities().vy);

    System.out.println("velocities: " + velocities);

    System.out.println(offset.getDegrees());
    System.out.println(velocities.getAngle());
    System.out.println(input.getAngle());

    assertEquals(
        offset.getSin() > 0,
        velocities
                .getAngle()
                .orElse(Rotation2d.ZERO)
                .minus(input.getAngle().orElse(Rotation2d.ZERO))
                .getSin()
            > 0);

    assertEquals(drive.pose().getRotation().getSin(), target.getRotation().getSin(), 0.05);
  }

  @ParameterizedTest
  @EnumSource(
      value = AllianceStationID.class,
      names = {"RED_1", "BLUE_1"})
  void zeroHeadingFacesAwayFromAlliance(AllianceStationID station) {
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.notifyNewData();

    runToCompletion(scheduler, drive.resetGyro(Rotation2d.fromDegrees(90)));
    runToCompletion(scheduler, drive.zeroHeading());
    fastForward(scheduler, 2);

    assertEquals(0, drive.heading().minus(Constants.allianceRotation()).getRadians(), 1e-6);
  }

  @Test
  void headingFollowsAlliance() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
    DriverStationSim.notifyNewData();
    fastForward(scheduler, 2);
    assertEquals(0, drive.heading().minus(Constants.allianceRotation()).getRadians(), 1e-6);

    DriverStationSim.setAllianceStationId(AllianceStationID.RED_1);
    DriverStationSim.notifyNewData();
    fastForward(scheduler, 2);
    assertEquals(0, drive.heading().minus(Constants.allianceRotation()).getRadians(), 1e-6);

    // swiching while enabled should not change heading
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
    DriverStationSim.notifyNewData();
    fastForward(scheduler, 2);
    assertEquals(0, drive.heading().getRadians(), 1e-6);
  }

  @Test
  void initialAllianceHeading() throws Exception {
    // since no alliance is set, the heading should be 180 right now
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.UNKNOWN);
    DriverStationSim.notifyNewData();

    Drive rebootedDrive = Drive.create(scheduler);
    DriverStationSim.setAllianceStationId(AllianceStationID.RED_1); // heading should be 0
    DriverStationSim.notifyNewData();
    fastForward(scheduler, 2);

    Rotation2d heading = rebootedDrive.heading();
    rebootedDrive.close();

    assertEquals(0, heading.minus(Constants.allianceRotation()).getRadians(), 1e-6);
  }
}
