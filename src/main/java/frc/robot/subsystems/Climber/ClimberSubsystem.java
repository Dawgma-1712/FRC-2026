package frc.robot.subsystems.Climber;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import org.littletonrobotics.junction.Logger;



public class ClimberSubsystem extends SubsystemBase{

    ClimberIO io;
    private final ClimberIOInputsAutoLogged inputs = new ClimberIOInputsAutoLogged();
    
    public ClimberSubsystem(ClimberIO io){
        this.io = io;
    }

    public void ZeroMotorEncoder(){
        io.ZeroMotorEncoder();
    }

    public void setClimberPosition(double position){
        io.setClimberPosition(position);
    }

    public double getClimberPosition(){
        return inputs.positionRotations;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Climber", inputs);
    }

    @Override
    public void simulationPeriodic() {
        io.simPeriodic();
    }
    
}
