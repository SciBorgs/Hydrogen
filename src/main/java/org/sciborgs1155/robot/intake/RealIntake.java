package org.sciborgs1155.robot.intake;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import org.sciborgs1155.lib.FaultLogger;
import static org.sciborgs1155.robot.intake.IntakeConstants.*;
import static org.sciborgs1155.robot.Ports.Intake.INTAKE_MOTOR;

public class RealIntake implements IntakeIO {
    private final SparkFlex intakeMotor;
    private final SparkFlexConfig config;
    private final RelativeEncoder encoder;


    public RealIntake() {
        intakeMotor = new SparkFlex(INTAKE_MOTOR, MotorType.kBrushless);

        encoder = intakeMotor.getEncoder();

        config = new SparkFlexConfig();

        config.inverted(true); // will delete this if motor doen't need to be inverted (look at CAD)
        config.smartCurrentLimit(STATOR_LIMIT);

        config.idleMode(IdleMode.kBrake);

        intakeMotor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        FaultLogger.register(intakeMotor);
    }
    
    
    //Sets voltage of intake
    public void setVoltage(double voltage){
        intakeMotor.setVoltage(voltage);
    }

    //Returns position of intake in radians 
    public double getPosition(){
        return encoder.getPosition();
    }

    //Returns velocity of intake in radians per second
    public double getVelocity(){
        return encoder.getVelocity();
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
