package org.sciborgs1155.robot.slapdown;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Current;

public class SlapdownConstants {
    // Hey you! As of 12/9/2026, these constants were copied from rookie bot.
    // Replace later!
    // David says hi
    public static final Current CURRENT_LIMIT = Amps.of(30);

    public static final double INTAKE_POWER = 0.85;
    public static final double GEARING = 2;
    public static final double MOI = 0.0045821517; // made by david pls fix later
    public static final Distance INTAKE_RADIUS = Meters.of(5); // made by david pls fix later
    public static final Angle MIN_ANGLE = Degrees.of(0); //made by david pls fix later
    public static final Angle MAX_ANGLE = Degrees.of(90); // made by david pls fix later
    public static final Angle STARTING_ANGLE = Degrees.of(0); // made by david pls fix later 
    public static final Current STATOR_LIMIT = Amps.of(1); // made by david pls fix later
}