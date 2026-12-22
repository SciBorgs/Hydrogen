package org.sciborgs1155.robot.slapdown;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;

import com.revrobotics.PersistMode;
import static org.sciborgs1155.robot.Ports.Intake.INTAKE_MOTOR;
import static org.sciborgs1155.robot.slapdown.SlapdownConstants.*;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import org.sciborgs1155.lib.FaultLogger;

public class RealSlapdown implements SlapdownIO {

    private final SparkFlex intakeMotor;
    private final SparkFlexConfig config;
    private final RelativeEncoder encoder;

    public RealSlapdown() {
        intakeMotor = new SparkFlex(INTAKE_MOTOR, MotorType.kBrushless);

        encoder = intakeMotor.getEncoder();

        config = new SparkFlexConfig();

        config.inverted(true); // will delete this if motor doen't need to be inverted (look at CAD)
        config.smartCurrentLimit((int) STATOR_LIMIT.in(Amps));
        config.idleMode(IdleMode.kBrake);

        intakeMotor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        FaultLogger.register(intakeMotor);
    }
    
    //Sets voltage of intake
    @Override
    public void setVoltage(double voltage){
        intakeMotor.setVoltage(voltage);
    }
    //Returns position of intake in radians 
    public Angle getPosition(){
        double position =
        encoder.getPosition()
            / SlapdownConstants.GEARING; // gear ratio to covert motor rotations to physical rotations
        return Radians.of(position * (2 * Math.PI));
    }

    //Returns velocity of intake in radians per second
    public AngularVelocity getVelocity(){
        return RadiansPerSecond.of((encoder.getVelocity() / SlapdownConstants.GEARING) * (2 * Math.PI) / 60.0);
    }

    //Stops motor (does nothing here)
    public void stop(){
        intakeMotor.setVoltage(0.0);
    }

    //Dies
    public void close()
    {
        intakeMotor.close();
    }

    
}
