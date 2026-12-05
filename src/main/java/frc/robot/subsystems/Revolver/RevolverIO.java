package frc.robot.subsystems.Revolver;

import org.littletonrobotics.junction.AutoLog;

public interface RevolverIO {

    @AutoLog
    public static class RevolverIOInputs {
        public double velocityRotationsPerSec = 0.0;
        public double statorCurrentAmps = 0.0;
    }

    public default void updateInputs(RevolverIOInputs inputs) {}

    public default void setRevolverPercentOutput(double percentOutput) {}

    public default void periodic() {}

}
