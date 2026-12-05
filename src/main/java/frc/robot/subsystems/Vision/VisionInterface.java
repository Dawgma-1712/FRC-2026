package frc.robot.subsystems.Vision;

import org.littletonrobotics.junction.AutoLog;
import edu.wpi.first.math.geometry.Pose3d;

public interface VisionInterface {

    @AutoLog
    public static class VisionIOInputs {
        // accepted robot pose estimates since the last loop, from all cameras
        public Pose3d[] poseObservations = new Pose3d[0];
        public double[] observationTimestamps = new double[0];
    }

    /** Update the inputs with the latest vision data. VisionSubsystem applies them to odometry. */
    public default void updateInputs(VisionIOInputs inputs) {}
}
