package frc.robot.subsystems.Vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.littletonrobotics.junction.Logger;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonPipelineResult;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.Constants.FieldConstants;
import frc.Constants.VisionConstants;
import frc.Constants.VisionConstants.SimulationConstants;
import frc.robot.subsystems.Swerve.CommandSwerveDrivetrain;

/** Vision sim based on PhotonLib rather than whatever I was doing before */
public class VisionSim implements VisionInterface {

    private final CommandSwerveDrivetrain drivetrain;
    private final VisionSystemSim visionSim = new VisionSystemSim("main");

    private final SimCamera back;
    private final SimCamera front;

    public VisionSim(CommandSwerveDrivetrain drivetrain) {
        this.drivetrain = drivetrain;

        visionSim.addAprilTags(VisionConstants.APRIL_TAG_POSES);

        // despite the name, these constants are robot -> camera transforms
        back = new SimCamera("LimelightBack", VisionConstants.LIMELIGHT_BACK_TO_ROBOT);
        front = new SimCamera("LimelightFront", VisionConstants.LIMELIGHT_FRONT_TO_ROBOT);

        // shows the robot, cameras, and visible tags on a Field2d
        SmartDashboard.putData("Vision/SimField", visionSim.getDebugField());
        Logger.recordOutput("Vision/BlueHub", FieldConstants.BLUE_HUB_POSE);
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        // ponytail: uses the odometry pose as "truth", so vision can't correct drift that the sim never creates
        visionSim.update(drivetrain.getState().Pose);

        List<EstimatedRobotPose> estimates = new ArrayList<>();
        back.update(estimates);
        front.update(estimates);

        inputs.poseObservations = estimates.stream().map(e -> e.estimatedPose).toArray(Pose3d[]::new);
        inputs.observationTimestamps = estimates.stream().mapToDouble(e -> e.timestampSeconds).toArray();
    }

    /** One simulated camera plus the pose estimator that reads its results. */
    private class SimCamera {
        
        private final String name;
        private final PhotonCamera camera;
        private final PhotonCameraSim cameraSim;
        private final PhotonPoseEstimator poseEstimator;

        SimCamera(String name, Transform3d robotToCamera) {
            this.name = name;
            camera = new PhotonCamera(name);

            SimCameraProperties props = new SimCameraProperties();
            props.setCalibration(SimulationConstants.LIMELIGHT_RES_WIDTH, SimulationConstants.LIMELIGHT_RES_HEIGHT, diagonalFov());
            props.setCalibError(0.35, 0.10);  // pixel noise (avg, std dev)
            props.setFPS(30);
            props.setAvgLatencyMs(35);
            props.setLatencyStdDevMs(5);

            // passing the field layout makes the sim compute multi-tag results like a real coprocessor
            cameraSim = new PhotonCameraSim(camera, props, VisionConstants.APRIL_TAG_POSES);
            cameraSim.setMaxSightRange(SimulationConstants.LIMELIGHT_VIEW_RANGE);
            visionSim.addCamera(cameraSim, robotToCamera);

            poseEstimator = new PhotonPoseEstimator(VisionConstants.APRIL_TAG_POSES, robotToCamera);
        }

        void update(List<EstimatedRobotPose> estimates) {
            for (PhotonPipelineResult result : camera.getAllUnreadResults()) {
                Optional<EstimatedRobotPose> estimate = poseEstimator.estimateCoprocMultiTagPose(result);
                if (estimate.isEmpty()) estimate = poseEstimator.estimateLowestAmbiguityPose(result);

                Logger.recordOutput("Vision/" + name + "/TagCount", result.getTargets().size());
                Logger.recordOutput("Vision/" + name + "/TagPoses", result.getTargets().stream()
                    .flatMap(t -> VisionConstants.APRIL_TAG_POSES.getTagPose(t.getFiducialId()).stream())
                    .toArray(Pose3d[]::new));
                Logger.recordOutput("Vision/" + name + "/HasEstimate", estimate.isPresent());

                if (estimate.isEmpty()) continue;

                Logger.recordOutput("Vision/" + name + "/EstimatedPose", estimate.get().estimatedPose);
                estimates.add(estimate.get());
            }
        }
    }

    // PhotonLib wants a diagonal FOV, Constants has horizontal/vertical
    private static Rotation2d diagonalFov() {
        double h = Math.tan(SimulationConstants.LIMELIGHT_HORIZONTAL_FOV / 2);
        double v = Math.tan(SimulationConstants.LIMELIGHT_VERTICAL_FOV / 2);
        return Rotation2d.fromRadians(2 * Math.atan(Math.hypot(h, v)));
    }
}
