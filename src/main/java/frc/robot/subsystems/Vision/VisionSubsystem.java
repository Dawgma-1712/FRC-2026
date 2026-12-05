package frc.robot.subsystems.Vision;

import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Swerve.CommandSwerveDrivetrain;

public class VisionSubsystem extends SubsystemBase {

    private final CommandSwerveDrivetrain drivetrain;
    private final VisionInterface visionIO;
    private final VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();

    public VisionSubsystem(CommandSwerveDrivetrain drivetrain, VisionInterface visionInterface) {
        this.drivetrain = drivetrain;
        this.visionIO = visionInterface;
    }

    @Override
    public void periodic() {
        visionIO.updateInputs(inputs);
        Logger.processInputs("Vision", inputs);

        for (int i = 0; i < inputs.poseObservations.length; i++) {
            drivetrain.addVisionMeasurement(inputs.poseObservations[i].toPose2d(), inputs.observationTimestamps[i]);
        }
    }
}
