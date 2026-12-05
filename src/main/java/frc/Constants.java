package frc;

import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.AngularVelocity;

import static edu.wpi.first.units.Units.Inches;

// Remember to use the correct subclass so our code stays organized please
public final class Constants {

  public static class DriveConstants {
        // Auto constants
        public static final int drive_kP = 20;
        public static final int drive_kI = 0;
        public static final int drive_kD = 0;

        public static final int rotation_kP = 7;
        public static final int rotation_kI = 0;
        public static final int rotation_kD = 0;
        public static final PathConstraints GAME_CONSTRAINTS = new PathConstraints(4, 4, Units.degreesToRadians(540), Units.degreesToRadians(720));
    }

  public static class OperatorConstants {

    public static final int DRIVER_JOYSTICK_PORT = 0;
    public static final int OPERATOR_JOYSTICK_PORT = 1;

    public static final int DRIVER_LX = 0;
    public static final int DRIVER_LY = 1;
    public static final int DRIVER_RX = 2;
    public static final int DRIVER_RY = 3;

    public static final int DRIVER_X = 1;
    public static final int DRIVER_Y = 4;
    public static final int DRIVER_A = 2;
    public static final int DRIVER_B = 3;

    public static final int DRIVER_LB = 5;
    public static final int DRIVER_RB = 6;
    public static final int DRIVER_LT = 7;
    public static final int DRIVER_RT = 8;

    public static final int DRIVER_BACK = 9;
    public static final int DRIVER_START = 10;

    public static final int DRIVER_LS = 11;
    public static final int DRIVER_RS = 12;

    public static final int OPERATOR_LX = 0;
    public static final int OPERATOR_LY = 1;
    public static final int OPERATOR_RX = 4;
    public static final int OPERATOR_RY = 5;
    public static final int OPERATOR_LT = 2;
    public static final int OPERATOR_RT = 3;

    public static final int OPERATOR_A = 1;
    public static final int OPERATOR_B = 2;
    public static final int OPERATOR_X = 3;
    public static final int OPERATOR_Y = 4;

    public static final int OPERATOR_LB = 5;
    public static final int OPERATOR_RB = 6;

    public static final int OPERATOR_BACK = 7;
    public static final int OPERATOR_START = 8;

    public static final int OPERATOR_LS = 9;
    public static final int OPERATOR_RS = 10;

  }

  public static class IdConstants {

    // INTAKE
    public static final int ANGLE_MOTOR_ID = 13;
    public static final int ANGLE_FOLLOWER_MOTOR_ID = 14;
    public static final int INTAKE_MOTOR_ID = 15;
    public static final int INTAKE_MOTOR_2_ID = 21;
    public static final int INTAKE_ANGLE_ENCODER_ID = 9;  // TEMP

    // REVOLVER
    public static final int REVOLVER_MOTOR_ID = 16;

    // LAUNCHER
    public static final int LAUNCH_MOTOR_ID = 17;
    public static final int LAUNCH_FOLLOWER_ID = 18;
    public static final int KICK_MOTOR_ID = 19;
    public static final int HOOD_MOTOR_ID = 20;
    public static final int FUEL_FEED_SENSOR_ID = 21;  // CANRange
    public static final int HOOD_ENCODER_ID = 8;
  
    // CLIMBER
    public static final int CLIMBER_MOTOR_ID = 22;
    public static final int CLIMBER_FOLLOWER_ID = 23;

    // VISION
    public static final String LIMELIGHT_BACK_ID = "limelight-back";
    public static final String LIMELIGHT_FRONT_ID = "limelight-front";

  }

  public static class IntakeConstants {

    public static final double POSITION_TOLERANCE = 2.0;  // in degrees

    public static final double ANGLE_kP = 0.02;
    public static final double ANGLE_kI = 0.0;
    public static final double ANGLE_kD = 0.0;

    public static final double ANGLE_kS = 0.0;
    public static final double ANGLE_kV = 1.45;
    public static final double ANGLE_kA = 0.0;
    public static final double ANGLE_kG = 0.15;

    public static final double ANGLE_CRUISE_VELOCITY = 90;
    public static final double ANGLE_ACCELERATION = 150;
    public static final double ANGLE_JERK = 1600;

    public static final double EXTENDED_INTAKE_ANGLE = 90;
    public static final double STOWED_INTAKE_ANGLE = 0;
    public static final double ENCODER_OFFSET = 75.7;

    public static final double ANGLE_REDUCTION = 99;

    public static final double MIN_ANGLE = 0.0;
    public static final double MAX_ANGLE = 90.0;

    public static final double INTAKE_DUTY_CYCLE = 1;
  }

  public static class LauncherConstants {

    public static final double GRAVITY = 9.8;    
    public static final double HUB_HEIGHT_METERS = 1.8288;
    public static final double LAUNCHER_HEIGHT_METERS = 1;  // completely arbitrary
    public static final double FLYWHEEL_WHEEL_DIAMETER = 4;  // in inches

    // Bang bang stuff??

    public static final double BANG_BANG_LAUNCHER_kP = 999999;
    public static final double BANG_BANG_LAUNCHER_kI = 0;
    public static final double BANG_BANG_LAUNCHER_kD = 0;
    public static final double BANG_BANG_LAUNCHER_kV = 0.0;
    public static final double BANG_BANG_LAUNCHER_kS = 0.0;

    public static final double AT_SPEED_TOLERANCE_RPS = 1;

    public static final double LAUNCHER_PEAK_FORWARD_TORQUE_CURRENT = 40.0;
    public static final double LAUNCHER_PEAK_REVERSE_TORQUE_CURRENT = 0.0;
    public static final double LAUNCHER_PEAK_FORWARD_DUTY_CYCLE = 1.0;
    public static final double LAUNCHER_PEAK_REVERSE_DUTY_CYCLE = 0.0;

    // end bang bang stuff

    public static final double LAUNCH_kP = 0.2;
    public static final double LAUNCH_kI = 0.0;
    public static final double LAUNCH_kD = 0.0;
    public static final double LAUNCH_kV = 0.13;
    public static final double LAUNCH_kS = 0.0;

    public static final MotorAlignmentValue isFollowerAligned = MotorAlignmentValue.Opposed;

    public static final double KICKER_kP = 0.1;
    public static final double KICKER_kI = 0.0;
    public static final double KICKER_kD = 0.0;
    public static final double KICKER_kV = 0.0;
    public static final double KICKER_kS = 0.0;

    public static final double HOOD_kP = .55;
    public static final double HOOD_kI = 0.0;
    public static final double HOOD_kD = 0.01;

    public static final double HOOD_kS = 0.0;
    public static final double HOOD_kG = 0.0;
    public static final double HOOD_kV = 0.0;

    public static final double KICKER_PERCENT_OUTPUT = 0.9;

    public static final double BANG_BANG_TARGET_VELOCITY_TOLERANCE = 0.95;
    public static final double TARGET_HOOD_TOLERANCE_DEGREES = 1.0;
    public static final AngularVelocity TARGET_VELOCITY_TOLERANCE = edu.wpi.first.units.Units.RotationsPerSecond.of(10);

    public static final double BASE_ANGLE = 0;
    public static final double MAX_HOOD_OFFSET = 40.0;

    public static final Transform3d ROBOT_TO_LAUNCHER_TRANSFORM = new Transform3d(
                                                                      new Translation3d(Units.inchesToMeters(-4), Units.inchesToMeters(4.7), Units.inchesToMeters(0)),
                                                                      new Rotation3d()
                                                                  );
    public static final double DEBOUNCE_LENGTH = 0.1; //in seconds how long the change must be real until you idk just search ts up
    public static final Distance FUEL_FEED_DISTANCE = Inches.of(4);  // the maximum the canrange should measure when a fuel is being fed
    public static final double SHOOT_WAIT_LENGTH = 5;
  }

  public static class VisionConstants {

    public static final AprilTagFieldLayout APRIL_TAG_POSES = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark);

    public static final Transform3d LIMELIGHT_BACK_TO_ROBOT = new Transform3d(
                                                                  new Translation3d(-0.3937, -0.1016, 0.5969),
                                                                  new Rotation3d(0, Math.toRadians(0), Math.toRadians(0)
                                                              ));
    public static final Transform3d LIMELIGHT_FRONT_TO_ROBOT = new Transform3d(
                                                                  new Translation3d(-0, -0.0, 0.254 + 0.0508), 
                                                                  new Rotation3d(0, Math.toRadians(-30), Math.toRadians(0)
                                                              ));

    public static class SimulationConstants {

      public static final double LIMELIGHT_VIEW_RANGE = 5.0;  // distance in meters that the limelight can see
      public static final double LIMELIGHT_HORIZONTAL_FOV = Math.toRadians(82);  // in radians
      public static final double LIMELIGHT_VERTICAL_FOV = Math.toRadians(56.2);  // in radians
      public static final int LIMELIGHT_RES_WIDTH = 1280;  // pixels, used by the PhotonLib sim
      public static final int LIMELIGHT_RES_HEIGHT = 800;
      public static final double INCHES_PER_METER = 39.37;

    }

  }

  public static class RevolverConstants {
    
    public static final double SHOOTING_PERCENTAGE_OUTPUT = 0.3;

  }

  public static class ClimberConstants {
    public static final double CLIMBER_kP = 0;
    public static final double CLIMBER_kI = 0;
    public static final double CLIMBER_kD = 0;

    public static final double CLIMBER_kS = 0.25;
    public static final double CLIMBER_kV = 0.12;
    public static final double CLIMBER_kA = 0.01;

    public static final double ANGLE_CRUISE_VELOCITY = 40;
    public static final double ANGLE_ACCELERATION = 80;
    public static final double ANGLE_JERK = 1600;

  }

public static class FieldConstants {

    // 2026 Rebuilt field (Andymark perimeter) — hub center derived from AprilTag positions
    // Red Hub: average of tag IDs 2,3,4,5. Blue Hub: average of tag IDs 18,19,20,21.
    // Z-height is the funnel top, NOT the tag height.

    public static final Pose3d BLUE_HUB_POSE = new Pose3d(
        new Translation3d(
            Units.inchesToMeters(193.44),   // avg X of blue hub tags 18-21
            Units.inchesToMeters(154.82),   // avg Y of blue hub tags 18-21
            Units.inchesToMeters(72)        // funnel top height
        ),
        new Rotation3d(0, 0, 0)
    );
    public static final Pose2d BLUE_HUB_POSE2D = new Pose2d(
        Units.inchesToMeters(193.44),
        Units.inchesToMeters(154.82),
        Rotation2d.fromDegrees(0)
    );

    public static final Pose3d RED_HUB_POSE = new Pose3d(
        new Translation3d(
            Units.inchesToMeters(456.68),   // avg X of red hub tags 2-5
            Units.inchesToMeters(161.82),   // avg Y of red hub tags 2-5
            Units.inchesToMeters(72)        // funnel top height
        ),
        new Rotation3d(0, 0, 0)
    );
    public static final Pose2d RED_HUB_POSE2D = new Pose2d(
        Units.inchesToMeters(456.68),
        Units.inchesToMeters(161.82),
        Rotation2d.fromDegrees(0)
    );

public static final Pose3d BLUE_FEED_POSE = new Pose3d(
        new Translation3d(
            Units.inchesToMeters(0),   // avg X of blue hub tags 18-21
            Units.inchesToMeters(154.82),   // avg Y of blue hub tags 18-21
            Units.inchesToMeters(72)        // funnel top height
        ),
        new Rotation3d(0, 0, 0)
    );
    public static final Pose3d RED_FEED_POSE = new Pose3d(
        new Translation3d(
            VisionConstants.APRIL_TAG_POSES.getFieldLength(),
            Units.inchesToMeters(161.82),   // avg Y of red hub tags 2-5
            Units.inchesToMeters(72)        // funnel top height
        ),
        new Rotation3d(0, 0, 0)
    );
    public static final Distance RED_TRENCH_LINE = edu.wpi.first.units.Units.Inches.of(651.22 - 182.11);
    public static final Distance BLUE_TRENCH_LINE = edu.wpi.first.units.Units.Inches.of(182.11);

    public static final Distance FUNNEL_RADIUS = edu.wpi.first.units.Units.Inches.of(24);
    public static final Distance FUNNEL_HEIGHT = edu.wpi.first.units.Units.Inches.of(72 - 56.4);
}

}