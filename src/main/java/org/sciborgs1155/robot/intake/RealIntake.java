package org.sciborgs1155.robot.intake;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import org.sciborgs1155.lib.FaultLogger;

public class RealIntake implements IntakeIO {
    private final SparkFlex intakeMotor;
    private final SparkFlexConfig config;
    private final RelativeEncoder encoder;


    public RealIntake() {
        intakeMotor = new SparkFlex(HOOD_MOTOR, MotorType.kBrushless);

        encoder = hoodMotor.getEncoder();

        config = new SparkFlexConfig();

        config.inverted(true); // will delete this if motor doen't need to be inverted (look at CAD)
        config.smartCurrentLimit((int) STATOR_LIMIT.in(Amps));

        config.idleMode(IdleMode.kBrake);

        hoodMotor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        FaultLogger.register(hoodMotor);
    }
    
    
    //Sets voltage of intake
    public void setVoltage(double voltage){
        
    }

    //Returns position of intake in radians 
    public Angle getPosition(){
        
    }

    //Returns velocity of intake in radians per second
    public AngularVelocity getVelocity(){
        
    }

    //Stops motor (does nothing here)
    public void stop(){
        
    }

    //Dies
    public void close()
    {
        intakeMotor.close();
    }

    
}
