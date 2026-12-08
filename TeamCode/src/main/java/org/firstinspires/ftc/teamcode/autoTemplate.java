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
// Keeps the unfinished example hidden from the Driver Station OpMode list.
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
// Base class that provides hardwareMap, telemetry, and OpMode lifecycle methods.
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
// Measures elapsed time in each autonomous state.
import com.qualcomm.robotcore.util.ElapsedTime;

// Used to convert Limelight's heading to radians for Pedro.
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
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
@Autonomous(name = "Autonomous Template", group = "Templates")
// Remove this annotation after editing and testing the template for your robot.
@Disabled
public class autoTemplate extends LinearOpMode {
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
    private static final double SHOOTER_TARGET_VELOCITY = 1150;
    // Keep the shooter running this long before starting the shooter-intake / transfer motor.
    private static final long SHOOTER_SPINUP_DELAY_MS = 2000;

    // Time spent feeding the preload shot, measured from entry into that state.
    private static final long PRELOAD_SHOT_TIME_MS = 2500;
    // Time to run the floor intake at the pickup location.
    private static final long INTAKE_TIME_MS = 1800;
    // Time to run the shooter intake / transfer motor before driving away.
    private static final long SHOOTER_INTAKE_TIME_MS = 700;
    // Maximum feed duration for the AprilTag-in-range shot.
    private static final long GOAL_SHOT_TIME_MS = 2500;
    // Maximum time to aim; after this the state machine continues even without alignment.
    private static final long AIM_TIMEOUT_MS = 2000;
    // Advance past a path segment if localization shows no progress for this long.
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
        // Shoot the preloaded game piece before driving.
        PRELOAD_SHOT,
        // Follow the Pedro path to the pickup location.
        DRIVE_TO_PICKUP,
        // Run the floor intake for INTAKE_TIME_MS.
        INTAKE,
        // Run the shooter-intake / transfer motor for SHOOTER_INTAKE_TIME_MS.
        RUN_SHOOTER_INTAKE,
        // Follow the Pedro path from pickup to the shooting position.
        DRIVE_TO_GOAL,
        // Use AprilTag horizontal error to turn toward the selected goal.
        AIM_AT_GOAL,
        // Shoot the preload using the configured shooter speed.
        SHOOT_AT_GOAL,
        // Follow the final path to the park location.
        DRIVE_TO_PARK,
        // Stop the state machine and wait for the OpMode to end.
        FINISHED
    }

    // Configure all pasted waypoint headings below as degrees.
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // CHANGE THESE POSES: paste your Pedro starting point and waypoint coordinates here.
    // Values are X inches, Y inches, and heading in degrees.
    private final Pose start = poseFactory.of(82.75, 129.75, 90);
    // CHANGE THIS to the endpoint for the path to your pickup.
    private final Pose pickup = poseFactory.of(82.75, 128.75, 90);
    // CHANGE THIS to the location where the robot should aim/shoot.
    private final Pose shootingPosition = poseFactory.of(115.75, 108.75, 90);
    // CHANGE THIS to the final park waypoint.
    private final Pose park = poseFactory.of(130.75, 30.75, 180);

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
    // Tracks how long the active path has gone without measurable pose progress.
    private final ElapsedTime pathProgressTimer = new ElapsedTime();
    // First state to run after the Driver Station starts autonomous.
    private AutoStep step = AutoStep.PRELOAD_SHOT;
    // Prevents restarting a Pedro path every loop iteration.
    private boolean pathStarted;
    private double lastProgressX;
    private double lastProgressY;
    private double lastProgressHeading;
    // Ensures timed mechanism actions are started only once per state.
    private boolean stepInitialized;
    // Tracks whether the shooter-intake / transfer motor is currently running.
    private boolean shooterIntakeRunning;
    // True when the latest fresh Limelight result contains one or more AprilTags.
    private boolean aprilTagVisible;
    // Latest horizontal angle to the nearest visible AprilTag; NaN means no tag is visible.
    private double lastTargetX = Double.NaN;
    // Nearest visible AprilTag range in inches; NaN means range could not be measured.
    private double lastTargetRangeInches = Double.NaN;

    @Override
    public void runOpMode() {
        // Build the Pedro follower using the project's primary Constants configuration.
        drive = PedroDriveSubsystem.primary(hardwareMap);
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
        // Take an initial odometry update before start.
        drive.update();

        // Report whether required systems initialized successfully.
        telemetry.addData("Status", "Ready");
        telemetry.addData("Limelight", limelight.isReady() ? "Ready" : limelight.error());
        // Reminder on where Pedro Pathing paths should be pasted.
        telemetry.addLine("Copy your Pedro Pathing path code into pathToPickup(), pathToGoal(), and pathToPark().");
        // Send initialization information to Driver Station.
        telemetry.update();

        // Wait for the driver to press PLAY.
        waitForStart();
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
                    // Correct Pedro's field pose using the Limelight robot pose.
                    updateFieldPose(result);
                    // Track the nearest AprilTag angle and range for aiming and shot decisions.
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
            // Fire the preload, then shootFor() advances to DRIVE_TO_PICKUP.
            case PRELOAD_SHOT:
                shootFor(PRELOAD_SHOT_TIME_MS, SHOOTER_TARGET_VELOCITY);
                break;
            // Follow the first path; on completion, advance to INTAKE.
            case DRIVE_TO_PICKUP:
                followPath(pathToPickup(), AutoStep.INTAKE);
                break;
            // EXAMPLE ACTION: start intake once, then stop it after the configured duration.
            case INTAKE:
                if (!stepInitialized) {
                    intake.runIn();
                    stepInitialized = true;
                }
                if (stepTimer.milliseconds() >= INTAKE_TIME_MS) {
                    intake.stop();
                    // CHANGE NEXT STATE to insert a different action after intake.
                    advanceTo(AutoStep.RUN_SHOOTER_INTAKE);
                }
                break;
            // EXAMPLE ACTION: run transfer motor once, then advance when its timer expires.
            case RUN_SHOOTER_INTAKE:
                if (!stepInitialized) {
                    shooterIntake.run();
                    stepInitialized = true;
                }
                if (stepTimer.milliseconds() >= SHOOTER_INTAKE_TIME_MS) {
                    shooterIntake.stop();
                    // CHANGE NEXT STATE to choose what happens after transfer.
                    advanceTo(AutoStep.DRIVE_TO_GOAL);
                }
                break;
            // Follow the second path; on completion, advance to AIM_AT_GOAL.
            case DRIVE_TO_GOAL:
                followPath(pathToGoal(), AutoStep.AIM_AT_GOAL);
                break;
            // Aim using the latest fresh AprilTag result.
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
            Pose pose = drive.pose();
            lastProgressX = pose.x();
            lastProgressY = pose.y();
            lastProgressHeading = pose.heading();
            pathProgressTimer.reset();
        // Pedro leaves FOLLOW mode when the path is complete.
        } else if (!drive.follower().following()) {
            pathStarted = false;
            advanceTo(nextStep);
        } else {
            Pose pose = drive.pose();
            double dx = pose.x() - lastProgressX;
            double dy = pose.y() - lastProgressY;
            double headingDelta = Math.atan2(
                    Math.sin(pose.heading() - lastProgressHeading),
                    Math.cos(pose.heading() - lastProgressHeading)
            );
            boolean madeProgress =
                    Math.hypot(dx, dy) >= PATH_PROGRESS_DISTANCE_INCHES
                            || Math.abs(Math.toDegrees(headingDelta))
                            >= PATH_PROGRESS_HEADING_DEGREES;

            if (madeProgress) {
                lastProgressX = pose.x();
                lastProgressY = pose.y();
                lastProgressHeading = pose.heading();
                pathProgressTimer.reset();
            } else if (pathProgressTimer.milliseconds() >= PATH_STALL_TIMEOUT_MS) {
                drive.follower().stop();
                pathStarted = false;
                advanceTo(nextStep);
            }
        }
    }

    // Runs the shooter until the requested duration expires or autonomous stops.
    private void shootFor(long durationMs, double targetVelocity) {
        // A missing tag or a tag outside the configured range sends the robot to the next path.
        if (step == AutoStep.SHOOT_AT_GOAL && !isTagInShootingRange()) {
            stopShooting();
            advanceTo(AutoStep.DRIVE_TO_PARK);
            return;
        }

        // Command the flywheel toward the selected speed.
        shooter.setVelocity(targetVelocity);
        // Wait two seconds from the start of this shot before moving a piece into the shooter.
        if (stepTimer.milliseconds() >= SHOOTER_SPINUP_DELAY_MS && !shooterIntakeRunning) {
            // Run transfer motor to deliver the game piece to the wheel.
            shooterIntake.run();
            shooterIntakeRunning = true;
        }
        // When the shot window ends, stop feeding and select the next route state.
        if (stepTimer.milliseconds() >= durationMs) {
            stopShooting();
            // Preload is followed by pickup; the goal shot is followed by parking.
            advanceTo(step == AutoStep.PRELOAD_SHOT
                    ? AutoStep.DRIVE_TO_PICKUP
                    : AutoStep.DRIVE_TO_PARK);
        }
    }

    // Turns in place to center the nearest visible AprilTag when it is in shooting range.
    private void aimAtGoal() {
        // If no tag is visible or it is not in range, skip this shot and follow the next path.
        if (!isTagInShootingRange()) {
            drive.follower().stop();
            advanceTo(AutoStep.DRIVE_TO_PARK);
            return;
        }

        // Prevent an endless wait if the tag never centers; skip the shot on timeout.
        if (stepTimer.milliseconds() >= AIM_TIMEOUT_MS) {
            drive.follower().stop();
            advanceTo(AutoStep.DRIVE_TO_PARK);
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

    // Reads Limelight's robot field pose and uses it to correct Pedro localization.
    private void updateFieldPose(LLResult result) {
        // The botpose is calculated from the Limelight's configured field map.
        Pose3D botpose = result.getBotpose();
        // Ignore incomplete results rather than replacing Pedro pose with invalid values.
        if (botpose == null || botpose.getPosition() == null || botpose.getOrientation() == null) {
            return;
        }

        // IMPORTANT: configure Limelight's field map, origin, and axes to match Pedro's coordinates.
        Position position = botpose.getPosition().toUnit(DistanceUnit.INCH);
        // Pedro uses radians here; Limelight orientation is converted from its reported yaw.
        double heading = botpose.getOrientation().getYaw(AngleUnit.RADIANS);
        // Replace the follower's estimated pose with this camera's field-space estimate.
        drive.setPose(new Pose(position.x, position.y, heading));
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
        // Leave the intake running only when the next state is INTAKE.
        if (nextStep != AutoStep.INTAKE) {
            intake.stop();
        }
        // Leave transfer running only when it is the next state's action.
        if (nextStep != AutoStep.RUN_SHOOTER_INTAKE) {
            shooterIntake.stop();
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
        // Get the latest combined Pedro/Limelight pose estimate.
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

    // CHANGE THIS METHOD: paste your Pedro Pathing 3 path-to-pickup code here.
    // Its start/end poses should match start and pickup above.
    private Path pathToPickup() {
        // EXAMPLE ONLY: replace this return with your copied Pedro-generated path expression.
        return Paths.line(start, pickup).tangent();
    }

    // CHANGE THIS METHOD: paste your Pedro Pathing 3 path-to-shooting-position code here.
    // Its start/end poses should match pickup and shootingPosition above.
    private Path pathToGoal() {
        // EXAMPLE ONLY: replace this return with your copied Pedro-generated path expression.
        return Paths.line(pickup, shootingPosition).constant(shootingPosition);
    }

    // CHANGE THIS METHOD: paste your Pedro Pathing 3 path-to-park code here.
    // Its start/end poses should match shootingPosition and park above.
    private Path pathToPark() {
        // EXAMPLE ONLY: replace this return with your copied Pedro-generated path expression.
        return Paths.line(shootingPosition, park).tangent();
    }

    // Keeps a calculated motor command between its lower and upper limits.
    private static double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }
}
