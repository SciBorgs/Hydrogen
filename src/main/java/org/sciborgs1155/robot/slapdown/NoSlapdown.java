package org.sciborgs1155.robot.slapdown;


import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;

public class NoSlapdown { 
    //Sets voltage of intake
    void setVoltage(double voltage){
        return;
    }

    //Returns position of intake in radians 
    Angle getPosition(){
        return Radians.of(0.0);
    }

    //Returns velocity of intake in radians per second
    AngularVelocity getVelocity(){
        return RadiansPerSecond.of(0.0);
    }

    //Stops motor (does nothing here)
    void stop(){
        return;
    }

    //Dies
    void close() throws Exception {}

    
}
