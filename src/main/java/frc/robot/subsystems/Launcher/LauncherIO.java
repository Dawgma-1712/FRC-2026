package frc.robot.subsystems.Launcher;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Angle;

import org.littletonrobotics.junction.AutoLog;

public interface LauncherIO {

    @AutoLog
    public static class LauncherIOInputs {
        public double launcherVelocityRotationsPerSec = 0.0;
        public double kickerVelocityRotationsPerSec = 0.0;
        public double hoodPositionDegrees = 0.0;
        public boolean hoodEncoderConnected = false;
        public boolean hasFuelIntaked = false;
    }

    /** Reads all sensors. Called exactly once per loop, before anything uses the inputs. */
    public default void updateInputs(LauncherIOInputs inputs) {}

    public default void setLauncherVelocity(AngularVelocity shooterRPS) {}
    
    public default void setKickerPercentOutput(double PercentOutput) {}

    public default void hoodControlLoop() {}

    public default void setHoodAngle(Angle goalAngle) {}

    public default void setLauncherPercentOutput(double goalOutput) {

    }

    public default void inGameHoodOffset(double offset){
        
    }

    public default void intakeFuel() {}
}
