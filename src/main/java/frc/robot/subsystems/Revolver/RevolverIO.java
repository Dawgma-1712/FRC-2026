package frc.robot.subsystems.Revolver;

import edu.wpi.first.units.measure.AngularVelocity;

import edu.wpi.first.units.Units;

public interface RevolverIO {

    public default void setRevolverPercentOutput(double percentOutput) {}

    public default AngularVelocity getRevolverVelocity() {
        return Units.RadiansPerSecond.of(0);
    }

    public default void periodic() {}


    
}
