package frc.robot.subsystems.Revolver;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import org.littletonrobotics.junction.Logger;



public class RevolverSubsystem extends SubsystemBase {

    RevolverIO io;
    private final RevolverIOInputsAutoLogged inputs = new RevolverIOInputsAutoLogged();

    public RevolverSubsystem(RevolverIO io) {
        this.io = io;
    }

    public void setRevolverPercentOutput(double velocity) {
        io.setRevolverPercentOutput(velocity);
    }

    public AngularVelocity getRevolverVelocity() {
        return Units.RotationsPerSecond.of(inputs.velocityRotationsPerSec);
    }

    public void stop() {
        setRevolverPercentOutput(0);
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Revolver", inputs);
    }

}
