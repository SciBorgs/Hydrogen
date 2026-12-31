@SuppressWarnings ("PMD.CommentedOutCode")
// package org.sciborgs1155.robot.commands;

// import choreo.auto.AutoFactory;
// import choreo.auto.AutoRoutine;
// import java.util.function.Supplier;
// import org.sciborgs1155.robot.Robot;
// import org.sciborgs1155.robot.drive.Drive;
// import org.sciborgs1155.robot.ops.AutonOpMode;
// import org.wpilib.command3.Command;
// import org.wpilib.command3.Mechanism;
// import org.wpilib.math.geometry.Pose2d;
// import org.wpilib.math.geometry.Rotation2d;

// public class SampleAuto extends AutonOpMode {
//   public AutoRoutine sample;

//   private final AutoFactory factory;
//   private final Drive drive;

//   public Supplier<Pose2d> pose;

//   public SampleAuto(Robot robot, Drive drive) {
//     super(robot, drive);
//     this.drive = drive;
//     Command auto =
//             Command.requiring(drive)
//                 .executing(co -> {
//                 co.fork(drive.driveTo(new Pose2d(0.0, 0.0, new Rotation2d(Math.PI))));
//                 })
//                 .named("sample auto");
//     factory =
//         new AutoFactory(() -> drive.pose(), drive.resetGyro(new Rotation2d(Math.PI))
//             auto,
//             false,
//             drive);
//   }
// }
