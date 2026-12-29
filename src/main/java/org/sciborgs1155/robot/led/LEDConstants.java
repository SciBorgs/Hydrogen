package org.sciborgs1155.robot.led;

import static org.wpilib.units.Units.Meters;

import org.wpilib.units.measure.Distance;

public final class LEDConstants {

  // The length of the LED Strip.
  public static final int LED_LENGTH = 120;
  // The distance between two LEDs on the LED Strip.
  public static final Distance LED_SPACING = Meters.of(0.01);

  private LEDConstants() {}
}
