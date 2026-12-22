package org.sciborgs1155.robot.slapdown;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static org.sciborgs1155.robot.slapdown.SlapdownConstants.*;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import static edu.wpi.first.units.Units.*;

public class SimSlapdown implements SlapdownIO {
      private final SingleJointedArmSim sim = 
      new SingleJointedArmSim(
        DCMotor.getKrakenX44(1),
        GEARING,
        MOI,
        INTAKE_RADIUS.in(Meters),
        MIN_ANGLE.in(Radians),
        MAX_ANGLE.in(Radians),
        true,
        STARTING_ANGLE.in(Radians));
    //sets voltage of intake
    //params: the voltage
    @Override
    public void setVoltage(double voltage){
        sim.setInputVoltage(voltage);
    }

    //returns position of intake in radians 
    //params: none
    @Override
    public Angle getPosition(){
        return Radians.of(sim.getAngleRads());
    }

    //returns velocity of intake in radians per second
    //params: none
    @Override
    public AngularVelocity getVelocity(){
        return RadiansPerSecond.of(sim.getVelocityRadPerSec());
    }

    //idk why i added this but it's good for being concise for setting power to 0
    //no param
    @Override
    public void stop(){
        sim.setState(STARTING_ANGLE.in(Radians),0);
    }

    //meant to free up memory after program termination
    //this prevents memory overflow when the robot creates new data for the new subsystems
    @Override 
    public void close(){}
}
