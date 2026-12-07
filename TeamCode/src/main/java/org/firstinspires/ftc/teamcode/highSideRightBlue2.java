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

    // Shoot only when the nearest visible AprilTag is at or closer than this distance.
    private static final double SHOOTING_RANGE_INCHES = 24;
    // Shooter wheel target speed, in the motor's velocity units.
    private static final double SHOOTER_TARGET_VELOCITY = 1125;
    // Start the shooter intake one second after the shooter wheel starts.
    private static final long SHOOTER_SPINUP_DELAY_MS = 1000;
    // Shot duration leaves 1.5 seconds for the shooter intake after its start delay.
    private static final long PRELOAD_SHOT_TIME_MS = 2500;
    // Keep the floor intake running this long after reaching point4.
    private static final long INTAKE_CLEAR_TIME_MS = 2000;
    // Shot duration leaves 1.5 seconds for the shooter intake after its start delay.
    private static final long GOAL_SHOT_TIME_MS = 2500;
    // Maximum time to aim; after this the state machine continues even without alignment.
    private static final long AIM_TIMEOUT_MS = 2000;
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
        // Shoot the preloaded game piece before driving.
        PRELOAD_SHOT,
        // Drive from the starting pose to the first field point.
        DRIVE_TO_POINT2,
        // Start the intake, then continue to point3 with it running.
        INTAKE,
        // Drive to point3 and point4 while keeping the intake running.
        DRIVE_TO_POINT3,
        DRIVE_TO_POINT4,
        // Let the intake clear for two seconds, then turn it off.
        WAIT_INTAKE_OFF,
        // Search and aim at point4; if no in-range tag, continue to point5.
        CHECK_TAG_AT_POINT4,
        // Use AprilTag horizontal error to turn toward the selected tag.
        AIM_AT_GOAL,
        // Drive to point5 if point4 has no in-range AprilTag.
        DRIVE_TO_POINT5,
        // Continue from the intermediate waypoint to the second tag-search point.
        DRIVE_TO_POINT6,
        // Search and aim at point6; if no in-range tag, continue to park.
        CHECK_TAG_AT_POINT6,
        // Shoot when a visible AprilTag is in range and centered.
        SHOOT_AT_GOAL,
        // Follow the final path to the park location.
        DRIVE_TO_PARK,
        // Stop the state machine and wait for the OpMode to end.
        FINISHED
    }

    // Configure all pasted waypoint headings below as degrees.
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Robot starts facing opposite the first path's travel direction and backs toward point2.
    private final Pose start = poseFactory.of(83.8655, 130.6012, 90);
    // First point after shooting the preload.
    private final Pose point2 = poseFactory.of(83.8655, 106.1375, -90);
    // Intake is switched on at point2 and stays on through point3 and point4.
    private final Pose point3 = poseFactory.of(130.2495, 106.6505, -179.3664);
    // The robot waits here for two seconds, then turns the intake off and searches for tags.
    private final Pose point4 = poseFactory.of(129.3469, 133.3817, 91.934);
    // Intermediate waypoint on the route from point4 to the second tag-search point.
    private final Pose point5 = poseFactory.of(84.2606, 131.1753, 2.8016);
    // Second tag-search point if no in-range tag is found at point4.
    private final Pose point6 = poseFactory.of(84.0349, 11.0271, 89.8924);
    // Final park location if no in-range tag is found at point6.
    private final Pose park = poseFactory.of(128.2866, 46.3251, -141.4219);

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
    private AutoStep step = AutoStep.PRELOAD_SHOT;
    // Prevents restarting a Pedro path every loop iteration.
    private boolean pathStarted;
    // Ensures timed mechanism actions are started only once per state.
    private boolean stepInitialized;
    // Tracks whether the shooter-intake / transfer motor is currently running.
    private boolean shooterIntakeRunning;
    // True when the latest fresh Limelight result contains one or more AprilTags.
    private boolean aprilTagVisible;
    // State to continue to if the current AprilTag search cannot produce a shot.
    private AutoStep noTagNextStep = AutoStep.DRIVE_TO_POINT5;
    // Actual waypoint where the current AprilTag shot is taken, for the subsequent park path.
    private Pose tagSearchPose = point4;
    // Latest horizontal angle to the nearest visible AprilTag; NaN means no tag is visible.
    private double lastTargetX = Double.NaN;
    // Nearest visible AprilTag range in inches; NaN means range could not be measured.
    private double lastTargetRangeInches = Double.NaN;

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
                false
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
        telemetry.addLine("Edit pathToPoint2/3/4/5/6 and pathToPark() with your Pedro Pathing paths.");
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
            // Fire the preload, then drive from the starting pose to point2.
            case PRELOAD_SHOT:
                shootFor(PRELOAD_SHOT_TIME_MS, SHOOTER_TARGET_VELOCITY);
                break;
            // Drive to point2; intake starts when this path completes.
            case DRIVE_TO_POINT2:
                followPath(pathToPoint2(), AutoStep.INTAKE);
                break;
            // Start the intake once, then continue with it running.
            case INTAKE:
                if (!stepInitialized) {
                    intake.runIn();
                    stepInitialized = true;
                }
                advanceTo(AutoStep.DRIVE_TO_POINT3);
                break;
            // Drive to point3 and point4 with the intake running.
            case DRIVE_TO_POINT3:
                followPath(pathToPoint3(), AutoStep.DRIVE_TO_POINT4);
                break;
            case DRIVE_TO_POINT4:
                followPath(pathToPoint4(), AutoStep.WAIT_INTAKE_OFF);
                break;
            // Keep the intake on for two seconds at point4, then stop and check for tags.
            case WAIT_INTAKE_OFF:
                if (stepTimer.milliseconds() >= INTAKE_CLEAR_TIME_MS) {
                    intake.stop();
                    advanceTo(AutoStep.CHECK_TAG_AT_POINT4);
                }
                break;
            // Shoot here if a tag is in range; otherwise travel to point5.
            case CHECK_TAG_AT_POINT4:
                beginTagSearch(AutoStep.DRIVE_TO_POINT5);
                break;
            // Point4 had no in-range target; drive through the intermediate point5.
            case DRIVE_TO_POINT5:
                followPath(pathToPoint5(), AutoStep.DRIVE_TO_POINT6);
                break;
            // Continue to point6, the second AprilTag search point.
            case DRIVE_TO_POINT6:
                followPath(pathToPoint6(), AutoStep.CHECK_TAG_AT_POINT6);
                break;
            // Shoot here if a tag is in range; otherwise continue to park.
            case CHECK_TAG_AT_POINT6:
                beginTagSearch(AutoStep.DRIVE_TO_PARK);
                break;
            // Aim at the visible in-range tag, or follow the selected fallback route.
            case AIM_AT_GOAL:
                aimAtGoal();
                break;
            // Shoot only while a fresh AprilTag remains visible and is in range.
            case SHOOT_AT_GOAL:
                shootFor(GOAL_SHOT_TIME_MS, SHOOTER_TARGET_VELOCITY);
                break;
            // Follow the final path; on completion, advance to FINISHED.
            case DRIVE_TO_PARK:
                followPath(pathToPark(), AutoStep.FINISHED);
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
            advanceTo(noTagNextStep);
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
            // The preload is followed by point2; a goal shot is followed by parking.
            advanceTo(step == AutoStep.PRELOAD_SHOT
                    ? AutoStep.DRIVE_TO_POINT2
                    : AutoStep.DRIVE_TO_PARK);
        }
    }

    // Checks whether the nearest fresh AprilTag is in range before spending time aiming.
    private void beginTagSearch(AutoStep nextStepIfNoTag) {
        tagSearchPose = step == AutoStep.CHECK_TAG_AT_POINT4 ? point4 : point6;
        if (!isTagInShootingRange()) {
            advanceTo(nextStepIfNoTag);
            return;
        }
        noTagNextStep = nextStepIfNoTag;
        advanceTo(AutoStep.AIM_AT_GOAL);
    }

    // Turns in place to center the nearest visible AprilTag when it is in shooting range.
    private void aimAtGoal() {
        // If no tag is visible or it is not in range, follow the route's fallback path.
        if (!isTagInShootingRange()) {
            drive.follower().stop();
            advanceTo(noTagNextStep);
            return;
        }

        // Prevent an endless wait if the tag never centers; follow the fallback path on timeout.
        if (stepTimer.milliseconds() >= AIM_TIMEOUT_MS) {
            drive.follower().stop();
            advanceTo(noTagNextStep);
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
        // Keep intake running across point3, point4, and the timed clear at point4.
        if (nextStep != AutoStep.DRIVE_TO_POINT3
                && nextStep != AutoStep.DRIVE_TO_POINT4
                && nextStep != AutoStep.WAIT_INTAKE_OFF) {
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
        telemetry.addData("AprilTag X error", Double.isNaN(lastTargetX) ? "No tag" : "%.1f deg", lastTargetX);
        telemetry.addData("Nearest tag range", Double.isNaN(lastTargetRangeInches)
                ? "Unknown" : "%.1f in (shoot within %.1f in)",
                lastTargetRangeInches, SHOOTING_RANGE_INCHES);
        telemetry.addData("Shooter velocity", "%.0f", shooter.velocity());
        telemetry.addData("Limelight", limelight.isReady() ? "Ready" : limelight.error());
        telemetry.update();
    }

    // CHANGE THIS METHOD: paste the Pedro Pathing 3 path from start to point2 here.
    private Path pathToPoint2() {
        return Paths.line(start, point2).reverseTangent();
    }

    // CHANGE THIS METHOD: paste the Pedro Pathing 3 path from point2 to point3 here.
    private Path pathToPoint3() {
        return Paths.line(point2, point3).reverseTangent();
    }

    // CHANGE THIS METHOD: paste the Pedro Pathing 3 path from point3 to point4 here.
    private Path pathToPoint4() {
        return Paths.line(point3, point4).tangent();
    }

    // CHANGE THIS METHOD: paste the Pedro Pathing 3 path from point4 to point5 here.
    private Path pathToPoint5() {
        return Paths.line(point4, point5).reverseTangent();
    }

    // CHANGE THIS METHOD: paste the Pedro Pathing 3 path from point5 to point6 here.
    private Path pathToPoint6() {
        return Paths.line(point5, point6).reverseTangent();
    }

    // CHANGE THIS METHOD: paste the Pedro Pathing 3 path from point6 to park here.
    private Path pathToPark() {
        return Paths.line(tagSearchPose, park).reverseTangent();
    }

    // Keeps a calculated motor command between its lower and upper limits.
    private static double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }
}
