package org.sciborgs1155.lib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.sciborgs1155.lib.UnitTestingUtil.setupTests;
import static org.sciborgs1155.robot.Constants.DRIVE_BUS;
import static org.sciborgs1155.robot.Constants.DRIVE_CANPORT;

import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.sciborgs1155.lib.FaultLogger.FaultType;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;

// TODO: this class vomits print statements think of an alternative way to test FaultLogger
final class FaultLoggerTest {

  @BeforeAll
  static void reset() {
    FaultLogger.clear();
    FaultLogger.unregisterAll();
  }

  @BeforeEach
  void setup() {
    setupTests();
  }

  @Test
  void report() {
    NetworkTable base = NetworkTableInstance.getDefault().getTable("Faults");
    var activeInfos =
        base.getSubTable("Active Faults").getStringArrayTopic("infos").subscribe(new String[10]);
    var totalErrors =
        base.getSubTable("Total Faults").getStringArrayTopic("errors").subscribe(new String[10]);
    FaultLogger.update();
    FaultLogger.report("Test", "Example", FaultType.INFO);
    assertEquals(1, FaultLogger.activeFaults().size());
    FaultLogger.update();
    assertEquals(1, FaultLogger.totalFaults().size());
    assertEquals(1, activeInfos.get().length);
    assertEquals(0, totalErrors.get().length);

    // duplicate
    FaultLogger.report("Test", "Example", FaultType.INFO);
    assertEquals(1, FaultLogger.activeFaults().size());
    FaultLogger.update();
    assertEquals(1, FaultLogger.totalFaults().size());
    assertEquals(1, activeInfos.get().length);
    assertEquals(0, totalErrors.get().length);

    FaultLogger.report("Test2", "Example2", FaultType.ERROR);
    assertEquals(1, FaultLogger.activeFaults().size());
    FaultLogger.update();
    assertEquals(2, FaultLogger.totalFaults().size());
    assertEquals(0, activeInfos.get().length);
    assertEquals(1, totalErrors.get().length);
  }

  @Test
  void register() {
    NetworkTable base = NetworkTableInstance.getDefault().getTable("Faults");
    var activeErrors =
        base.getSubTable("Active Faults").getStringArrayTopic("errors").subscribe(new String[10]);
    var totalErrors =
        base.getSubTable("Total Faults").getStringArrayTopic("errors").subscribe(new String[10]);

    FaultLogger.update();
    FaultLogger.register(() -> true, "Recurring Test", "Idk", FaultType.ERROR);
    FaultLogger.update();
    FaultLogger.update();

    // System.out.println(totalErrors.get().toString());
    for (var e : totalErrors.get()) {
      System.out.println(e);
    }

    assertEquals(1, activeErrors.get().length);
    assertEquals(1, totalErrors.get().length);
  }

  @Test
  void registerSpark() {
    SparkFlex spark = new SparkFlex(DRIVE_CANPORT, 10, MotorType.kBrushless);
    FaultLogger.register(spark);
    spark.close();
  }

  @Test
  void registerTalon() {
    TalonFX talon = new TalonFX(10, DRIVE_BUS);
    FaultLogger.register(talon);
    talon.close();
  }
}
