package org.firstinspires.ftc.teamcode;

// Paths builds Pedro Pathing geometry such as lines and curves.
import com.pedropathing.api.Paths;
// PoseFactory lets the waypoints below use degrees for their headings.
import com.pedropathing.api.PoseFactory;
// Pose stores an X/Y field coordinate and robot heading.
import com.pedropathing.math.Pose;
// Path is the object the follower follows between waypoints.
import com.pedropathing.paths.Path;
// LLResult contains one Limelight frame of vision data.
import com.qualcomm.hardware.limelightvision.LLResult;
// FiducialResult describes each AprilTag seen in that frame.
import com.qualcomm.hardware.limelightvision.LLResultTypes;
// Registers this class as an FTC autonomous OpMode.
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
// Base class that provides hardwareMap, telemetry, and OpMode lifecycle methods.
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
// Measures elapsed time in each autonomous state.
import com.qualcomm.robotcore.util.ElapsedTime;

// Used to convert Limelight's heading to radians for Pedro.
// Used to convert Limelight's field position to inches.
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
// Limelight reports its robot pose as a 3D pose.
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
// The position component of the Limelight 3D pose.
import org.firstinspires.ftc.robotcore.external.navigation.Position;
// Shared storage used to hand the final autonomous pose to any teleop.
import org.firstinspires.ftc.teamcode.subsystems.AutoPoseHandoff;
// Controls the intake motor and intake rollers.
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
// Finds, starts, polls, and stops the Limelight camera.
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
// Creates the Pedro Pathing follower and provides access to its pose and paths.
import org.firstinspires.ftc.teamcode.subsystems.PedroDriveSubsystem;
// Controls shooter wheel velocity.
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
// Controls the shooter-intake / transfer motor.
import org.firstinspires.ftc.teamcode.subsystems.ShooterIntakeSubsystem;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// List is used for AprilTags found in a Limelight result.
import java.util.List;

// This label and group are shown when the OpMode is enabled.
@Autonomous(name = "highSideLeftRed2", group = "Autonomous")
public class highSideLeftRed2 extends LinearOpMode {
    // Hardware configuration names to search for when connecting to the Limelight.
    private static final String[] LIMELIGHT_NAMES = {"limelight"};
    // Name used if the subsystem makes a direct camera connection.
    private static final String LIMELIGHT_OBJECT_NAME = "limelight";
    // Direct-connect IP address for the camera; change this if your Limelight uses another IP.
    private static final String LIMELIGHT_IP = "172.29.0.1";
    // Network prefix used when searching for a directly connected Limelight.
    private static final String LIMELIGHT_SUBNET_PREFIX = "172.29.";
    // CHANGE THIS to the Limelight pipeline index configured for AprilTags.
    private static final int APRILTAG_PIPELINE = 0;
    // Camera polling frequency; the subsystem requests fresh results at this rate.
    private static final int LIMELIGHT_POLL_RATE_HZ = 50;
    private static final int RED_TAG_ID_MIN = 30;
    private static final int RED_TAG_ID_MAX = 37;

    // Shoot only when the nearest visible AprilTag is at or closer than this distance.
    private static final double SHOOTING_RANGE_INCHES = 24;
    // Shooter wheel target speed, in the motor's velocity units.
    private static final double SHOOTER_TARGET_VELOCITY = 1150;
    // Start the shooter intake one second after the shooter wheel starts.
    private static final long SHOOTER_SPINUP_DELAY_MS = 1000;
    // Shot duration leaves 1.5 seconds for the shooter intake after its start delay.
    private static final long PRELOAD_SHOT_TIME_MS = 2500;
    // Shot duration leaves 1.5 seconds for the shooter intake after its start delay.
    private static final long GOAL_SHOT_TIME_MS = 2500;
    // Maximum time to aim; after this the state machine continues even without alignment.
    private static final long AIM_TIMEOUT_MS = 2000;
    // Pause at point1 before beginning the path to point2.
    private static final long PATH1_PAUSE_MS = 3000;
    // Advance to the next path segment if localization shows no progress for this long.
    private static final long PATH_STALL_TIMEOUT_MS = 2000;
    private static final double PATH_PROGRESS_DISTANCE_INCHES = 0.5;
    private static final double PATH_PROGRESS_HEADING_DEGREES = 2.0;
    // If the tag is within this many degrees of image center, aim is considered complete.
    private static final double AIM_DEADBAND_DEGREES = 1.5;
    // Proportional conversion from horizontal tag error (degrees) to turn power.
    private static final double AIM_POWER_PER_DEGREE = 0.025;
    // Limit turn power so the robot aims gently; tune this on blocks.
    private static final double AIM_MAX_POWER = 0.25;
    // CHANGE THIS to -1.0 if aiming turns away from the AprilTag instead of toward it.
    private static final double AIM_TURN_SIGN = 1.0;
    // Ignore camera results older than this age, in milliseconds.
    private static final double MAX_LIMELIGHT_STALENESS_MS = 250;

    // Each enum value is one autonomous action/state, executed by runStep().
    private enum AutoStep {
        PRELOAD_AIM,
        // Shoot the preloaded game piece before driving.
        PRELOAD_SHOT,
        // Run the intake while traveling to point1.
        DRIVE_TO_POINT1,
        // Continue the second half of path1 at reduced speed.
        DRIVE_TO_POINT1_SLOW,
        // Pause at point1 before moving to point2.
        WAIT_AFTER_PATH1,
        // Stop the intake while traveling to point2.
        DRIVE_TO_POINT2,
        // Check for a visible tag at point2; continue to point3 if none is found.
        CHECK_TAG_AT_POINT2,
        // Follow path3 to point3.
        DRIVE_TO_POINT3,
        // Check for a tag at point3; continue to park if none is in range.
        CHECK_TAG_AT_POINT3,
        // Follow path4 to the park point.
        DRIVE_TO_POINT4,
        // Follow path5 to the final point.
        DRIVE_TO_POINT5,
        // Use AprilTag horizontal error to turn toward the selected tag.
        AIM_AT_GOAL,
        // Shoot when a visible AprilTag is in range and centered.
        SHOOT_AT_GOAL,
        // Stop the state machine and wait for the OpMode to end.
        FINISHED
    }

    // Configure all pasted waypoint headings below as degrees, rotated 180° for the Red side.
    // Change 72.0 to 70.75 if your visualizer uses 141.5" inner-wall coordinates.
    private final PoseFactory poseFactory = PoseFactory.degrees()
            .rotateAround(72.0, 72.0, 180);

// Robot start pose from the