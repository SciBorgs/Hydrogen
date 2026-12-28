package org.sciborgs1155.robot.ops;

import static java.lang.Math.log;
import static org.sciborgs1155.lib.LoggingUtils.log;
import static org.sciborgs1155.robot.Constants.PERIOD;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.function.Consumer;

import org.sciborgs1155.robot.Ports.OI;
import org.sciborgs1155.robot.Robot;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.command2.sysid.SysIdRoutine.Config;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;
import org.wpilib.command2.sysid.SysIdRoutine.Mechanism;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.opmode.Utility;
import org.wpilib.sysid.SysIdRoutineLog;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Velocity;
import org.wpilib.units.measure.Voltage;

import com.ctre.phoenix6.SignalLogger;

@Utility 
public class SysIdOps extends OpModeRobot{

    private final Robot robot;

    private final SysIdRoutine sysIdRoutine;

    private final CommandXboxController operator = new CommandXboxController(OI.OPERATOR);
    private final CommandXboxController driver = new CommandXboxController(OI.DRIVER);

    public SysIdRoutine sysid(Velocity<VoltageUnit> RAMP_RATE, Voltage STEP_VOLTAGE, Time TIMEOUT, String state, Robot hardware, Subsystem sub, Voltage volts) {
    sysIdRoutine = new SysIdRoutine(
        new Config(
            RAMP_RATE, 
            STEP_VOLTAGE, 
            TIMEOUT, 
            (state1) -> SignalLogger.writeString(state1 + "state", state1.toString())),
            new Mechanism((sub.setVoltage() != null ? (voltage -> setVoltage(voltage.in(Volts))) : volts), null, sub));
                // new Mechanism(voltage -> hardware.setVoltage(voltage.in(Volts)), null, sub));
    return sysIdRoutine;
}

//TODO: log sysid with telemetry

    public SysIdOps(Robot robot){
        this.robot = robot;
        this.sysIdRoutine = null;        
    }

    public void start(){
    }

    public void periodic(){
        //TODO: add state to withName
        driver.leftBumper().onTrue(sysIdRoutine.quasistatic(Direction.FORWARD).withName("quasistatic forward")); //qf
        driver.rightBumper().onTrue(sysIdRoutine.quasistatic(Direction.REVERSE).withName("quasistatic reverse")); //qb
        driver.leftTrigger().onTrue(sysIdRoutine.dynamic(Direction.FORWARD).withName("dyanmic forward")); //df
        driver.rightTrigger().onTrue(sysIdRoutine.dynamic(Direction.REVERSE).withName("dynamic reverse")); //db
    }

    @Override 
    public void nonePeriodic(){}

}
