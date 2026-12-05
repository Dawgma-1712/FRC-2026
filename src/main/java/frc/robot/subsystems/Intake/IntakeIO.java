package frc.robot.subsystems.Intake;

import java.util.function.Supplier;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.units.measure.Angle;

public interface IntakeIO {

    @AutoLog
    public static class IntakeIOInputs {
        public double angleDegrees = 0.0;
        public double goalAngleDegrees = 0.0;
        public boolean angleEncoderConnected = false;
    }

    public default void updateInputs(IntakeIOInputs inputs) {}

    public default void setIntakeMotorSpeed(double percentOutput) {}

    public default void setAngleMotorPercentOutput(double percentOutput) {}

    public default void setAngleMotorSupplier(Supplier<Double> stickSupplier) {}

    public default void setAngle(Angle target) {}

    public default void holdPosition() {}
    
    public default void controlLoop() {}
    
    public default void simPeriodic() {}
}
