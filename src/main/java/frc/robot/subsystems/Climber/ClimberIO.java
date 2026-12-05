package frc.robot.subsystems.Climber;

import org.littletonrobotics.junction.AutoLog;

public interface ClimberIO {

    @AutoLog
    public static class ClimberIOInputs {
        public double positionRotations = 0.0;
    }

    public default void updateInputs(ClimberIOInputs inputs) {}

    public default void ZeroMotorEncoder(){}

    public default void setClimberPosition(double position){}

    public default void simPeriodic() {}

}
