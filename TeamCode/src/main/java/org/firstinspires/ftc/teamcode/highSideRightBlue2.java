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

// List is used for AprilTags found in a Limelight result.
import java.util.List;

// This label and group are shown when the OpMode is enabled.
@Autonomous(name = "highSideRightBlue2", group = "Autonomous")
public class highSideRightBlue2 extends LinearOpMode {
    // Hardware configuration names to search for when connecting to the Limelight.
    private static final String[] LIMELIGHT_NAMES = {
            "limelight", "Limelight", "limelight3a", "Limelight3A"
    };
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

    // Shoot only when the nearest visible AprilTag is at or closer than this distance.
    private static final double SHOOTING_RANGE_INCHES = 24;
    // Shooter wheel target speed, in the motor's velocity units.
    private static final double SHOOTER_TARGET_VELOCITY = 1125;
    // Start the shooter intake one second after the shooter wheel starts.
    private static final long SHOOTER_SPINUP_DELAY_MS = 1000;
    // Shot duration leaves 1.5 seconds for the shooter intake after its start delay.
    private static final long PRELOAD_SHOT_TIME_MS = 2500;
    // Shot duration leaves 1.5 seconds for the shooter intake after its start delay.
    private static final long GOAL_SHOT_TIME_MS = 2500;
    // Maximum time to aim; after this the state machine continues even without alignment.
    private static final long AIM_TIMEOUT_MS = 2000;
    // Safety timeout for the in-place 180-degree turn at point5.
    private static final long POINT5_ROTATION_TIMEOUT_MS = 4000;
    // If the tag is within this many degrees of image center, aim is considered complete.
    private static final double AIM_DEADBAND_DEGREES = 1.5;
    // Proportional conversion from horizontal tag error (degrees) to turn power.
    private static final double AIM_POWER_PER_DEGREE = 0.025;
    // Limit turn power so the robot aims gently; tune this on blocks.
    private static final double AIM_MAX_POWER = 0.25;
    // CHANGE THIS to -1.0 if aiming turns away from the AprilTag instead of toward it.
    private static final double AIM_TURN_SIGN = 1.0;
    // Ignore camera results older than this age, in milliseconds.
    private static final double MAX_LIMELIGHT_STALENESS_MS = 500;

    // Each enum value is one autonomous action/state, executed by runStep().
    private enum AutoStep {
        PRELOAD_AIM,
        // Shoot the preloaded game piece before driving.
        PRELOAD_SHOT,
        // Follow path1 to point1, then path2 to point2.
        DRIVE_TO_POINT1,
        DRIVE_TO_POINT2,
        // Turn on intake after reaching point2.
        INTAKE,
        // Follow path3 to point3, then stop intake and follow path4 to point4.
        DRIVE_TO_POINT3,
        // Pause at point3 for one second while intake collects balls.
        WAIT_AT_POINT3,
        DRIVE_TO_POINT4,
        // Turn 180 degrees at point4 before checking for an AprilTag.
        ROTATE_AT_POINT4,
        // Look for a tag at point4 and shoot if one is in range.
        CHECK_TAG_AT_POINT4,
        // Use AprilTag horizontal error to turn toward the selected tag.
        AIM_AT_GOAL,
        // Follow path5 to point5.
        DRIVE_TO_POINT5,
        // Turn 180 degrees at point5 before checking for an AprilTag.
        ROTATE_AT_POINT5,
        // Look for a tag at point5 and shoot if one is in range.
        CHECK_TAG_AT_POINT5,
        // Follow path6 to final point6/park.
        DRIVE_TO_POINT6,
        // Shoot when a visible AprilTag is in range and centered.
        SHOOT_AT_GOAL,
        // Stop the state machine and wait for the OpMode to end.
        FINISHED
    }

    // Configure all pasted waypoint headings below as degrees.
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Robot start pose from the Pedro Pathing route.
    private final Pose start = poseFactory.of(83.8655, 130.6012, 90);
    // Supplied Pedro Pathing waypoints; headings are in degrees.
    private final Pose point1 = poseFactory.of(84.42, 116.85, -90);
    private final Pose point2 = poseFactory.of(127.48, 109.24, -179.3664);
    private final Pose point3 = poseFactory.of(127.31, 128.21, 91.934);
    // Arrive facing the goal (+X) before checking Limelight AprilTags.
    private final Pose point4 = poseFactory.of(82, 128.22, 0);
    private final Pose point5 = poseFactory.of(84.0349, 20, 89.8924);
    private final Pose point6 = poseFactory.of(124.69, 46.47, -144.3853);

    // Pedro Pathing follower wrapper: owns robot movement and odometry.
    private PedroDriveSubsystem drive;
    // Shooter flywheel subsystem.
    private ShooterSubsystem shooter;
    // Floor intake subsystem.
    private IntakeSubsystem intake;
    // Motor that transfers pieces from intake to shooter.
    private ShooterIntakeSubsystem shooterIntake;
    // Camera subsystem used to read AprilTags and robot field pose.
    private LimelightSubsystem limelight;

    // Timer restarted every time the state machine enters a new action.
    private final ElapsedTime stepTimer = new ElapsedTime();
    // First state to run after the Driver Station starts autonomous.
    private AutoStep step = AutoStep.PRELOAD_AIM;
    // Prevents restarting a Pedro path every loop iteration.
    private boolean pathStarted;
    // Ensures timed mechanism actions are started only once per state.
    private boolean stepInitialized;
    // Tracks whether the shooter-intake / transfer motor is currently running.
    private boolean shooterIntakeRunning;
    // True when the latest fresh Limelight result contains one or more AprilTags.
    private boolean aprilTagVisible;
    // Number of AprilTags reported in the most recently polled Limelight frame.
    private int aprilTagCount;
    // State to continue to after a tag check, whether a shot is taken or skipped.
    private AutoStep nextRouteStep = AutoStep.DRIVE_TO_POINT5;
    // Latest horizontal angle to the nearest visible AprilTag; NaN means no tag is visible.
    private double lastTargetX = Double.NaN;
    // Nearest visible AprilTag range in inches; NaN means range could not be measured.
    private double lastTargetRangeInches = Double.NaN;
    // Heading to reach after turning 180 degrees at a tag-check point.
    private double rotationTarget;

    @Override
    public void runOpMode() {
        // Build the Pedro follower using the project's primary Constants configuration.
        drive = PedroDriveSubsystem.primary(hardwareMap);
        // Explicitly zero the drivetrain motors as soon as the follower initializes.
        drive.stopMotors();
        // Map the shooter flywheel using the shared subsystem.
        shooter = new ShooterSubsystem(hardwareMap);
        // Map the floor intake using the shared subsystem.
        intake = new IntakeSubsystem(hardwareMap);
        // Map the shooter intake / transfer motor.
        shooterIntake = new ShooterIntakeSubsystem(hardwareMap);
        // Create the Limelight helper with this robot's configured name and network values.
        limelight = new LimelightSubsystem(
                // FTC HardwareMap and the camera names to try.
                hardwareMap,
                LIMELIGHT_NAMES,
                // Direct connection identity and IP settings.
                LIMELIGHT_OBJECT_NAME,
                LIMELIGHT_IP,
                LIMELIGHT_SUBNET_PREFIX,
                // Camera poll rate, selected AprilTag pipeline, and direct connection disabled.
                LIMELIGHT_POLL_RATE_HZ,
                APRILTAG_PIPELINE,
                true
        );

        // Configure the flywheel for encoder velocity control.
        shooter.configureVelocityControl();
        // Make sure motors and servos start safely stopped.
        stopMechanisms();
        // Start camera polling before waiting for the start signal.
        limelight.start();
        // CHANGE THIS if your autonomous begins at a different field location.
        drive.setPose(start);
        // Ensure drivetrain output remains stopped while waiting for the start signal.
        drive.follower().stop();

        // Report whether required systems initialized successfully.
        telemetry.addData("Status", "Ready");
        telemetry.addData("Limelight", limelight.isReady() ? "Ready" : limelight.error());
        // Reminder on where Pedro Pathing paths should be pasted.
        telemetry.addLine("Edit pathToPoint1 through pathToPoint6() with your Pedro Pathing paths.");
        // Send initialization information to Driver Station.
        telemetry.update();

        // Keep the drivetrain at zero power for the entire initialization wait.
        while (!isStarted() && !isStopRequested()) {
            drive.stopMotors();
            idle();
        }
        // If stopped before start, shut down outputs and leave.
        if (!opModeIsActive()) {
            stopEverything();
            limelight.stop();
            return;
        }

        // Start the timer for the first enum state.
        stepTimer.reset();
        try {
            // Repeat until stopped or the FINISHED enum step has been reached.
            while (opModeIsActive() && step != AutoStep.FINISHED) {
                // Updates Pedro's localization and applies the current follower output.
                drive.update();

                // Get the newest camera result; null is possible if the camera is not ready.
                LLResult result = limelight.pollLatestResult();
                aprilTagCount = result == null || result.getFiducialResults() == null
                        ? 0
                        : result.getFiducialResults().size();
                // Only trust current, valid results that contain at least one AprilTag.
                if (isFreshAprilTagResult(result)) {
                    aprilTagVisible = true;
                    // Use Limelight targets for aiming/range without overriding Pedro localization.
                    updateTarget(result.getFiducialResults());
                } else {
                    // Do not continue aiming from a stale or missing camera result.
                    aprilTagVisible = false;
                    lastTargetX = Double.NaN;
                    lastTargetRangeInches = Double.NaN;
                }

                // Run the behavior assigned to the current enum state.
                runStep();
                // Show state, pose, target, shooter, and camera information.
                reportTelemetry();
                // Yield CPU time to the FTC runtime between iterations.
                idle();
            }
        } finally {
            // Stop every mechanism and stop the Pedro follower even if the OpMode exits early.
            stopEverything();
            // Update once more so the latest odometry is used for the handoff.
            drive.update();
            // Save final pose for any teleop to retrieve with AutoPoseHandoff.consume().
            AutoPoseHandoff.publish(drive.pose());
            // Stop camera polling when autonomous ends.
            limelight.stop();
        }
    }

    // This switch is the route's action list: add/reorder enum cases to customize it.
    private void runStep() {
        switch (step) {
            // Aim the preload at a visible tag; shoot anyway if no tag is found before timeout.
            case PRELOAD_AIM:
                aimAtPreload();
                break;
            // Fire the preload, then drive from the starting pose to point2.
            case PRELOAD_SHOT:
                shootFor(PRELOAD_SHOT_TIME_MS, SHOOTER_TARGET_VELOCITY);
                break;
            // Follow path1 from start to point1.
            case DRIVE_TO_POINT1:
                followPath(pathToPoint1(), AutoStep.DRIVE_TO_POINT2);
                break;
            // Follow path2 from point1 to point2.
            case DRIVE_TO_POINT2:
                followPath(pathToPoint2(), AutoStep.INTAKE);
                break;
            // Start intake after arriving at point2.
            case INTAKE:
                if (!stepInitialized) {
                    intake.runIn();
                    stepInitialized = true;
                }
                advanceTo(AutoStep.DRIVE_TO_POINT3);
                break;
            // Follow path3 to point3 while intake runs.
            case DRIVE_TO_POINT3:
                followPath(pathToPoint3(), AutoStep.WAIT_AT_POINT3);
                break;
            // Keep the intake running for one second at point3.
            case WAIT_AT_POINT3:
                if (stepTimer.milliseconds() >= 1000) {
                    advanceTo(AutoStep.DRIVE_TO_POINT4);
                }
                break;
            // Stop the floor intake at point3, then follow path4 to point4.
            case DRIVE_TO_POINT4:
                intake.stop();
                followPath(pathToPoint4(), AutoStep.ROTATE_AT_POINT4);
                break;
            // Turn in place by 180 degrees before looking for a tag at point4.
            case ROTATE_AT_POINT4:
                rotateForTagSearch(AutoStep.CHECK_TAG_AT_POINT4);
                break;
            // Check point4; shoot if a tag is in range, then continue to point5 either way.
            case CHECK_TAG_AT_POINT4:
                beginTagSearch(AutoStep.DRIVE_TO_POINT5);
                break;
            // Follow path5 from point4 to point5.
            case DRIVE_TO_POINT5:
                followPath(pathToPoint5(), AutoStep.ROTATE_AT_POINT5);
                break;
            // Turn in place by 180 degrees before looking for a tag at point5.
            case ROTATE_AT_POINT5:
                rotateForTagSearch(AutoStep.CHECK_TAG_AT_POINT5);
                break;
            // Wait briefly at point5 for a tag; shoot if found, then continue to point6 either way.
            case CHECK_TAG_AT_POINT5:
                beginTagSearch(AutoStep.DRIVE_TO_POINT6);
                break;
            // Follow path6 to point6, the final park point.
            case DRIVE_TO_POINT6:
                followPath(pathToPoint6(), AutoStep.FINISHED);
                break;
            // Aim at the visible in-range tag, or follow the selected fallback route.
            case AIM_AT_GOAL:
                aimAtGoal();
                break;
            // Shoot only while a fresh AprilTag remains visible and is in range.
            case SHOOT_AT_GOAL:
                shootFor(GOAL_SHOT_TIME_MS, SHOOTER_TARGET_VELOCITY);
                break;
            // Put any final stop/cleanup action here if you add one.
            case FINISHED:
                drive.follower().stop();
                break;
        }
    }

    // Starts a path once, then moves the state machine forward when Pedro stops following it.
    private void followPath(Path path, AutoStep nextStep) {
        // The current state has just begun: issue this path to the Pedro follower.
        if (!pathStarted) {
            drive.follower().follow(path);
            pathStarted = true;
        // Pedro leaves FOLLOW mode when the path is complete.
        } else if (!drive.follower().following()) {
            pathStarted = false;
            advanceTo(nextStep);
        }
    }

    // Runs the shooter until the requested duration expires or autonomous stops.
    private void shootFor(long durationMs, double targetVelocity) {
        // A missing tag or a tag outside the configured range sends the robot to its fallback.
        if (step == AutoStep.SHOOT_AT_GOAL && !isTagInShootingRange()) {
            stopShooting();
            advanceTo(nextRouteStep);
            return;
        }

        // Command the flywheel toward the selected speed.
        shooter.setVelocity(targetVelocity);
        // Wait one second from the start of this shot before moving a piece into the shooter.
        if (stepTimer.milliseconds() >= SHOOTER_SPINUP_DELAY_MS && !shooterIntakeRunning) {
            // Run transfer motor to deliver the game piece to the wheel.
            shooterIntake.run();
            shooterIntakeRunning = true;
        }
        // When the shot window ends, stop feeding and select the next route state.
        if (stepTimer.milliseconds() >= durationMs) {
            stopShooting();
            // The preload starts the route; a goal shot resumes at the next waypoint.
            advanceTo(step == AutoStep.PRELOAD_SHOT
                    ? AutoStep.DRIVE_TO_POINT1
                    : nextRouteStep);
        }
    }

    // Checks whether the nearest fresh AprilTag is in range before spending time aiming.
    private void beginTagSearch(AutoStep nextStepIfNoTag) {
        nextRouteStep = nextStepIfNoTag;
        drive.follower().stop();
        if (isTagInShootingRange()) {
            advanceTo(AutoStep.AIM_AT_GOAL);
        } else if (stepTimer.milliseconds() >= AIM_TIMEOUT_MS) {
            advanceTo(nextStepIfNoTag);
        }
    }

    // Rotates the robot 180 degrees from its heading on arrival at a tag-check point.
    private void rotateForTagSearch(AutoStep nextStep) {
        if (!stepInitialized) {
            rotationTarget = normalizeAngle(drive.pose().heading() + Math.PI);
            stepInitialized = true;
        }

        double headingError = normalizeAngle(rotationTarget - drive.pose().heading());
        if (Math.abs(Math.toDegrees(headingError)) <= AIM_DEADBAND_DEGREES
                || stepTimer.milliseconds() >= POINT5_ROTATION_TIMEOUT_MS) {
            drive.follower().stop();
            advanceTo(nextStep);
            return;
        }

        double turn = clamp(
                Math.toDegrees(headingError) * AIM_POWER_PER_DEGREE,
                -AIM_MAX_POWER,
                AIM_MAX_POWER
        );
        drive.follower().manual(0, 0, turn);
    }

    // Constrains an angle to the shortest signed rotation in radians.
    private double normalizeAngle(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    // Centers the preload on a visible AprilTag; still fires after timeout if none is visible.
    private void aimAtPreload() {
        if (aprilTagVisible && !Double.isNaN(lastTargetX)) {
            if (Math.abs(lastTargetX) <= AIM_DEADBAND_DEGREES) {
                drive.follower().stop();
                advanceTo(AutoStep.PRELOAD_SHOT);
                return;
            }

            double turn = clamp(
                    lastTargetX * AIM_POWER_PER_DEGREE * AIM_TURN_SIGN,
                    -AIM_MAX_POWER,
                    AIM_MAX_POWER
            );
            drive.follower().manual(0, 0, turn);
        }

        if (stepTimer.milliseconds() >= AIM_TIMEOUT_MS) {
            drive.follower().stop();
            advanceTo(AutoStep.PRELOAD_SHOT);
        }
    }

    // Turns in place to center the nearest visible AprilTag when it is in shooting range.
    private void aimAtGoal() {
        // If no tag is visible or it is not in range, follow the route's fallback path.
        if (!isTagInShootingRange()) {
            drive.follower().stop();
            advanceTo(nextRouteStep);
            return;
        }

        // Prevent an endless wait if the tag never centers; follow the fallback path on timeout.
        if (stepTimer.milliseconds() >= AIM_TIMEOUT_MS) {
            drive.follower().stop();
            advanceTo(nextRouteStep);
            return;
        }

        // If centered closely enough, stop turning and start the shot.
        if (Math.abs(lastTargetX) <= AIM_DEADBAND_DEGREES) {
            drive.follower().stop();
            advanceTo(AutoStep.SHOOT_AT_GOAL);
            return;
        }

        // Convert horizontal angular error to bounded turn power.
        double turn = clamp(
                lastTargetX * AIM_POWER_PER_DEGREE * AIM_TURN_SIGN,
                -AIM_MAX_POWER,
                AIM_MAX_POWER
        );
        // Ask Pedro's follower to apply manual rotation while holding translation at zero.
        drive.follower().manual(0, 0, turn);
    }

    // Finds the nearest tag in the current frame and stores its bearing and range.
    private void updateTarget(List<LLResultTypes.FiducialResult> tags) {
        lastTargetX = Double.NaN;
        lastTargetRangeInches = Double.NaN;
        for (LLResultTypes.FiducialResult tag : tags) {
            Pose3D tagPose = tag.getTargetPoseCameraSpace();
            if (tagPose == null || tagPose.getPosition() == null) {
                continue;
            }

            Position position = tagPose.getPosition().toUnit(DistanceUnit.INCH);
            double range = Math.sqrt(
                    position.x * position.x
                            + position.y * position.y
                            + position.z * position.z
            );
            if (Double.isNaN(lastTargetRangeInches) || range < lastTargetRangeInches) {
                lastTargetRangeInches = range;
                lastTargetX = tag.getTargetXDegreesNoCrosshair();
            }
        }
    }

    // Returns true only when a visible tag has a valid measured range within the shooting limit.
    private boolean isTagInShootingRange() {
        return aprilTagVisible
                && !Double.isNaN(lastTargetX)
                && !Double.isNaN(lastTargetRangeInches)
                && lastTargetRangeInches <= SHOOTING_RANGE_INCHES;
    }

    // Rejects missing, invalid, stale, or non-AprilTag frames.
    private boolean isFreshAprilTagResult(LLResult result) {
        return result != null
                && result.isValid()
                && result.getStaleness() <= MAX_LIMELIGHT_STALENESS_MS
                && result.getFiducialResults() != null
                && !result.getFiducialResults().isEmpty();
    }

    // Changes the active enum step and resets one-time action/path state.
    private void advanceTo(AutoStep nextStep) {
        // Stop leftover shooter outputs before entering another state.
        stopShooting();
        // Keep floor intake running on the path to point3 and during its one-second collection pause.
        if (nextStep != AutoStep.DRIVE_TO_POINT3 && nextStep != AutoStep.WAIT_AT_POINT3) {
            intake.stop();
        }
        // Store the new action and begin its timer.
        step = nextStep;
        stepTimer.reset();
        // Allow the next path state to start a new path.
        pathStarted = false;
        // Allow a timed mechanism state to start its motor once on entry.
        stepInitialized = false;
    }

    // Stops the flywheel and shooter-intake motor.
    private void stopShooting() {
        shooter.stop();
        shooterIntake.stop();
        shooterIntakeRunning = false;
    }

    // Stops all mechanisms before autonomous begins or exits.
    private void stopMechanisms() {
        stopShooting();
        intake.stop();
    }

    // Safe cleanup shared by normal completion and early OpMode stop.
    private void stopEverything() {
        stopMechanisms();
        // Stop the drivetrain follower if it has been initialized.
        if (drive != null) {
            drive.follower().stop();
        }
    }

    // Sends live state and sensor values to the Driver Station.
    private void reportTelemetry() {
        // Get Pedro's odometry pose; Limelight is used only for target aiming and range.
        Pose pose = drive.pose();
        telemetry.addData("Step", step);
        telemetry.addData("Field position", "X %.1f in, Y %.1f in", pose.x(), pose.y());
        telemetry.addData("Heading", "%.1f deg", Math.toDegrees(pose.heading()));
        telemetry.addData("AprilTag visible", aprilTagVisible);
        telemetry.addData("AprilTag count", aprilTagCount);
        telemetry.addData("AprilTag X error", Double.isNaN(lastTargetX) ? "No tag" : "%.1f deg", lastTargetX);
        telemetry.addData("Nearest tag range", Double.isNaN(lastTargetRangeInches)
                ? "Unknown" : "%.1f in (shoot within %.1f in)",
                lastTargetRangeInches, SHOOTING_RANGE_INCHES);
        telemetry.addData("Shooter velocity", "%.0f", shooter.velocity());
        telemetry.addData("Limelight", limelight.isReady() ? "Ready" : limelight.error());
        telemetry.addData("Limelight source / pipeline", "%s / %d",
                limelight.source(), limelight.pipeline());
        telemetry.update();
    }

    // Pedro Pathing path1: start to point1.
    private Path pathToPoint1() {
        return Paths.line(start, point1).tangent();
    }

    // Pedro Pathing path2: point1 to point2.
    private Path pathToPoint2() {
        return Paths.line(point1, point2).reverseTangent();
    }

    // Pedro Pathing path3: point2 to point3.
    private Path pathToPoint3() {
        return Paths.line(point2, point3).tangent();
    }

    // Pedro Pathing path4: point3 to point4.
    private Path pathToPoint4() {
        return Paths.line(point3, point4).reverseTangent();
    }

    // Pedro Pathing path5: point4 to point5.
    private Path pathToPoint5() {
        return Paths.line(point4, point5).reverseTangent();
    }

    // Pedro Pathing path6: point5 to point6.
    private Path pathToPoint6() {
        return Paths.line(point5, point6).reverseTangent();
    }

    // Keeps a calculated motor command between its lower and upper limits.
    private static double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }
}
