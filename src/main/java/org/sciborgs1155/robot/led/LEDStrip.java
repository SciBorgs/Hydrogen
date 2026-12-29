package org.sciborgs1155.robot.led;

import static org.sciborgs1155.robot.Ports.LEDs.LED_PORT;
import static org.sciborgs1155.robot.led.LEDConstants.LED_LENGTH;
import static org.sciborgs1155.robot.led.LEDConstants.LED_SPACING;
import static org.wpilib.telemetry.Telemetry.log;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Seconds;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.sciborgs1155.robot.Constants;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.NeedsNameBuilderStage;
import org.wpilib.driverstation.Alliance;
import org.wpilib.hardware.led.AddressableLED;
import org.wpilib.hardware.led.AddressableLEDBuffer;
import org.wpilib.hardware.led.LEDPattern;
import org.wpilib.system.RobotController;
import org.wpilib.util.Color;

public class LEDStrip implements Mechanism, AutoCloseable {
  private static final AddressableLED LED = new AddressableLED(LED_PORT);
  private static final AddressableLEDBuffer ALL_BUFFER = new AddressableLEDBuffer(LED_LENGTH);

  public final int startLED;
  public final int endLED;
  public final boolean inverted;
  private final AddressableLEDBuffer selfBuffer;

  static {
    LED.setLength(LED_LENGTH);
    LED.setData(ALL_BUFFER);
    LED.setStart(0); // TODO: test that
  }

  /**
   * Represents a set of LEDs on the full LED strip, which allows for different patterns to run
   * simultaneously on different regions of the LED strip.
   *
   * @param start The starting LED index, inclusive.
   * @param end The ending LED index, inclusive.
   * @param invert Whether or not apply the pattern backwards.
   */
  public LEDStrip(int start, int end, boolean invert) {
    startLED = start;
    endLED = end;
    inverted = invert;
    selfBuffer = new AddressableLEDBuffer(end - start + 1);
    setDefaultCommand(
        run(
                co -> {
                  while (true) {
                    update(
                        LEDPattern.rainbow(225, 225)
                            .scrollAtAbsoluteVelocity(MetersPerSecond.of(0.5), LED_SPACING));
                    co.yield();
                  }
                })
            .named("Rainbow"));
  }

  /** Rainbow LEDs, scrolling at 0.5 m/s. Very cool. */
  public Command solid(Color color) {
    return set(LEDPattern.solid(color));
  }

  /** Rainbow LEDs, scrolling at 0.5 m/s. Very cool. */
  public Command rainbow() {
    return set(
        LEDPattern.rainbow(225, 225)
            .scrollAtAbsoluteVelocity(MetersPerSecond.of(0.5), LED_SPACING));
  }

  /**
   * Sets a percent of the strip to a color from red to green LEDs, both depending on a given
   * percent.
   *
   * @param percent A double supplier that represents percent completion.
   */
  public Command progressGradient(DoubleSupplier percent) {
    return set(
        solidGradient(percent, 0)
            .mask(LEDPattern.progressMaskLayer(() -> 1 - percent.getAsDouble())));
  }

  /**
   * A color gradient representing the progress towards a target, like an elevator. When the goal is
   * reached, it becomes a solid line.
   *
   * @param percent A double supplier for the current progress percentage.
   * @param atGoal A boolean supplier that supplies whether the mechanism is at its goal.
   */
  public NeedsNameBuilderStage progressGradient(DoubleSupplier percent, BooleanSupplier atGoal) {
    return run(co -> {
      co.fork(
          set(
              solidGradient(percent, 0)
                  .mask(LEDPattern.progressMaskLayer(() -> 1 - percent.getAsDouble()))));
      co.waitUntil(atGoal);
      co.await(solid(Color.AQUA));
    });
  }

  /**
   * Sets the LEDPattern based on an error. If the error is within tolerance, the LEDStrip turns
   * blue.
   *
   * @param percentError The error. 1 is a really bad error while 0 is no error.
   * @param tolerance The allowed tolerance in error.
   */
  public Command error(DoubleSupplier error, double tolerance) {
    return set(solidGradient(error, tolerance));
  }

  /** A gradient of green to yellow LEDs, moving at 60 bpm, which synchronizes with many songs. */
  public Command music() {
    return set(
        LEDPattern.gradient(LEDPattern.GradientType.CONTINUOUS, Color.GREEN, Color.YELLOW)
            .mask(
                LEDPattern.progressMaskLayer(() ->
                    Math.sin(RobotController.getMeasureTime().in(Seconds) * Math.PI * 2) / 3
                        + 0.5)));
  }

  /** An alernating pattern of a given color and black that is scrolled through. */
  public Command scrolling(Color color) {
    return set(
        alternatingColor(color, 5, Color.BLACK, 5)
            .scrollAtAbsoluteVelocity(MetersPerSecond.of(0.25), LED_SPACING));
  }

  /** A breathing gradient that matches the alliance colors. */
  public Command autos() {
    if (Constants.alliance() == Alliance.RED) {
      return set(
          LEDPattern.gradient(LEDPattern.GradientType.CONTINUOUS, Color.FIRST_RED, Color.ORANGE_RED)
              .breathe(Seconds.of(1)));
    } else {
      return set(
          LEDPattern.gradient(LEDPattern.GradientType.CONTINUOUS, Color.FIRST_BLUE, Color.AQUA)
              .breathe(Seconds.of(1)));
    }
  }

  /** Blinks the LEDStrip white for 0.15 seconds, with a followng 0.15 seconds rest, twice. */
  public Command blink(Color color) {
    return set(LEDPattern.solid(color).blink(Seconds.of(0.2)));
  }

  /** Applies an LEDPattern to the set of LEDs controlled by the LEDStrip. */
  public Command set(LEDPattern pattern) {
    return run(
            co -> {
              update(pattern);
              co.park();
            })
        .named("set pattern");
  }

  private void update(LEDPattern pattern) {
    (inverted ? pattern.reversed() : pattern).applyTo(selfBuffer);
    for (int i = startLED; i <= endLED; i++) {
      ALL_BUFFER.setLED(i, selfBuffer.getLED(i - startLED));
    }
    LED.setData(ALL_BUFFER);
  }

  /** Alternates between two colors, for a given length for each. */
  private static LEDPattern alternatingColor(
      Color color1, int color1length, Color color2, int color2length) {
    return (reader, writer) -> {
      int bufLen = reader.getLength();
      for (int i = 0; i < bufLen; i++) {
        writer.setLED(i, ((i % (color1length + color2length)) < color1length) ? color1 : color2);
      }
    };
  }

  /**
   * Sets a solid color of a range from red to green, given an error double supplier. If the error
   * is less than a tolerance, it will be blue.
   */
  private static LEDPattern solidGradient(DoubleSupplier error, double tolerance) {
    return (reader, writer) -> {
      Color color =
          error.getAsDouble() < tolerance
              ? Color.AQUA
              : Color.fromHSV(
                  Math.clamp(Math.round((1 - error.getAsDouble()) * 45), 0, 50), 255, 255);
      int bufLen = reader.getLength();
      for (int i = 0; i < bufLen; i++) {
        writer.setLED(i, color);
      }
    };
  }

  @Override
  public void close() throws Exception {
    LED.close();
  }
}
