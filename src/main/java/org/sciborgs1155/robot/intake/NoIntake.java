package org.sciborgs1155.robot.intake;


import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;

public class NoIntake { 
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
    public void close() throws Exception {}

    
}
