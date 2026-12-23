package org.sciborgs1155.robot.slapdown;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;

public interface SlapdownIO extends AutoCloseable {

    /**
     * @param voltage
     *                the voltage to set the intake motor to.
     */
    void setVoltage(double voltage);

    /**
     * @return the position of the intake in radians.
     */
    Angle getPosition();

    // returns velocity of intake in radians per second
    // params: none
    AngularVelocity getVelocity();

    // idk why i added this but it's good for being concise for setting power to 0
    // no params
    void stop();

    // meant to free up memory after program termination
    // this prevents memory overflow when the robot creates new data for the new
    // subsystems
    @Override
    void close();
}