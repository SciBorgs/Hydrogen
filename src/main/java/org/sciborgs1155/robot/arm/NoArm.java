package org.sciborgs1155.robot.arm;

public class NoArm implements ArmIO {
    @Override
    public double position() {
        return 0;
    }

    @Override
    public double velocity() {
        return 0;
    }

    @Override
    public void setVoltage(double voltage) {}

    public void close() {}
}
