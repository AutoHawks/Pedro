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

// Used to convert Limelight's field position to inches.
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
// Limelight reports its robot pose as a 3D pose.
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
// The position component of the Limelight 3D pose.
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.pedro.Constants;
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
@Autonomous(name = "lowSideRightRed2", group = "Autonomous")
public class lowSideRightRed2 extends LinearOpMode {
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

    // Display range relative to the team's typical shooting distance.
    private static final double SHOOTING_RANGE_INCHES = 24;
    // Shooter wheel target speed, in the motor's velocity units.
    private static final double SHOOTER_TARGET_VELOCITY = 1150;
    // Keep the shooter running this long before starting the shooter-intake / transfer motor.
    private static final long SHOOTER_SPINUP_DELAY_MS = 1000;
    // Keep the floor intake running this long after the DRIVE_TO_SHOOT2 state begins.
    private static final long INTAKE_SHUTDOWN_DELAY_MS = 2000;
    // Pause at the intake endpoint before starting the driveToShoot2 route.
    private static final long INTAKE_ENDPOINT_PAUSE_MS = 1000;
    // Pause partway through the intake route before continuing to its endpoint.
    private static final long INTAKE_MIDPOINT_PAUSE_MS = 1000;

    // Maximum feed duration for a tag-assisted shot.
    private static final long GOAL_SHOT_TIME_MS = 3500;
    // If no AprilTag is seen within this time after autonomous starts, skip to parking.
    private static final long APRILTAG_SEARCH_TIMEOUT_MS = 20000;
    // Maximum time to aim; after this the state machine continues even without alignment.
    private static final long AIM_TIMEOUT_MS = 2000;
    // Scale Pedro's target path velocity for each intake-route segment.
    private static final double DRIVE_TO_INTAKE_FIRST_SEGMENT_SPEED_SCALE = 0.50;
    private static final double DRIVE_TO_INTAKE_FINAL_SEGMENT_SPEED_SCALE = 0.10;
    private static final double DRIVE_TO_INTAKE_PAUSE_FRACTION = 0.75;
    // Skip to the next route segment if pose stops making measurable progress.
    private static final long PATH_STALL_TIMEOUT_MS = 2000;
    private static final double PATH_PROGRESS_DISTANCE_INCHES = 0.5;
    private static final double PATH_PROGRESS_HEADING_DEGREES = 2.0;
    // If the tag is within this many degrees of image center, aim is considered complete.
    private static final double AIM_DEADBAND_DEGREES = 1.5;
    // Proportional conversion from horizontal tag error (degrees) to turn power.
    private static final double AIM_POWER_PER_DEGREE = 0.025;
    // Limit turn power so the robot aims gently; tune this on blocks.
    private static final double AIM_MAX_POWER = 0.25;
    // Flip the tag-aim turn direction so the robot turns right toward the target.
    private static final double AIM_TURN_SIGN = -1.0;
    // Ignore camera results older than this age, in milliseconds.
    private static final double MAX_LIMELIGHT_STALENESS_MS = 250;
    // Red alliance tag block: only these AprilTag IDs may become targets.
    private static final int RED_TAG_ID_MIN = 30;
    private static final int RED_TAG_ID_MAX = 37;

    public Pose getDriveToIntakeStart() {
        return driveToIntakeStart;
    }

    public Pose getDriveToShoot2Control1() {
        return driveToShoot2Control1;
    }

    // Each enum value is one autonomous action/state, executed by runStep().
    private enum AutoStep {
        // Wait at the starting pose until a visible AprilTag can be aimed at.
        FIND_TAG_AT_START,
        DRIVE_TO_ROTATE,
        DRIVE_TO_WALL,
        DRIVE_TO_INTAKE,
        WAIT_DURING_INTAKE,
        DRIVE_TO_INTAKE_END,
        WAIT_AFTER_INTAKE,
        DRIVE_TO_SHOOT2_THROUGH1,
        DRIVE_TO_SHOOT2_THROUGH2,
        DRIVE_TO_SHOOT2_THROUGH3,
        DRIVE_TO_SHOOT2_THROUGH4,
        DRIVE_TO_SHOOT2_THROUGH5,
        DRIVE_TO_SHOOT2_THROUGH6,
        DRIVE_TO_SHOOT2_THROUGH7,
        DRIVE_TO_SHOOT2,
        // Look for a tag at the end of driveToShoot2; continue to park if absent.
        FIND_TAG_AT_SHOOT2,
        // Use AprilTag horizontal error to turn toward the selected tag.
        AIM_AT_GOAL,
        // Shoot while an AprilTag remains visible.
        SHOOT_AT_GOAL,
        // Follow the final path to the park location.
        DRIVE_TO_PARK,
        // Stop the state machine and wait for the OpMode to end.
        FINISHED
    }

    // Configure all pasted waypoint headings below as degrees, rotated 180° for the Red side.
    // Change 72.0 to 70.75 if your visualizer uses 141.5" inner-wall coordinates.
    private final PoseFactory poseFactory = PoseFactory.degrees()
            .rotateAround(72.0, 72.0, 180);

    // These Blue coordinates are automatically rotated to the Red side by poseFactory.
    private final Pose start = poseFactory.of(81.6488, 9.0516, -90);
    private final Pose driveToRotate = poseFactory.of(82, 32.6166, 0);
    private final Pose driveToWallStart = poseFactory.of(82, 32.6166, 0);
    private final Pose driveToWall = poseFactory.of(82, 130, 0);
    private final Pose driveToIntakeStart = poseFactory.of(82, 130, 0);
    private final Pose driveToIntake = poseFactory.of(133, 134.5, 0);
    private final Pose driveToShoot2Start = poseFactory.of(133, 134.5, 0);
    private final Pose driveToShoot2 = poseFactory.of(82.5725, 15.1475, -90);
    private final Pose driveToShoot2Control1 = poseFactory.of(96.7137, 103.6467, 0);
    private final Pose driveToShoot2Through1 = poseFactory.of(107.8556, 28.7443, 0);
    private final Pose driveToShoot2Through2 = poseFactory.of(95.2302, 18.66, 180);
    private final Pose driveToParkStart = poseFactory.of(95.2302, 18.66, 180);
    private final Pose driveToPark = poseFactory.of(123.3945, 45.1461, 180);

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
    // Measures the AprilTag search window from the start of autonomous.
    private final ElapsedTime aprilTagSearchTimer = new ElapsedTime();
    // Tracks how long the active path has gone without measurable pose progress.
    private final ElapsedTime pathProgressTimer = new ElapsedTime();
    // Times the brief overlap between the intake and the start of driveToShoot2.
    private final ElapsedTime intakeShutdownTimer = new ElapsedTime();
    // First state to run after the Driver Station starts autonomous.
    private AutoStep step = AutoStep.FIND_TAG_AT_START;
    // Prevents restarting a Pedro path every loop iteration.
    private boolean pathStarted;
    private double lastProgressX;
    private double lastProgressY;
    private double lastProgressHeading;
    private Pose driveToIntakePausePoint;
    // Ensures timed mechanism actions are started only once per state.
    private boolean stepInitialized;
    // Tracks whether the shooter-intake / transfer motor is currently running.
    private boolean shooterIntakeRunning;
    // Keeps the floor intake on until its delayed shutdown has elapsed.
    private boolean intakeShutdownPending;
    // True when the latest fresh Limelight result contains one or more AprilTags.
    private boolean aprilTagVisible;
    // Remains true if any AprilTag was seen during the initial search window.
    private boolean aprilTagSeenDuringSearch;
    // Prevents the no-tag fallback from being triggered more than once.
    private boolean noTagFallbackActive;
    // Use the robot's current pose as the start for timeout fallback paths.
    private boolean parkFromCurrentPose;
    // Number of AprilTags reported in the most recently polled Limelight frame.
    private int aprilTagCount;
    // Latest horizontal angle to the nearest visible AprilTag; NaN means no tag is visible.
    private double lastTargetX = Double.NaN;
    // Nearest visible AprilTag range in inches; NaN means range could not be measured.
    private double lastTargetRangeInches = Double.NaN;
    // State to enter after the next tag-assisted shot finishes.
    private AutoStep nextRouteStep = AutoStep.DRIVE_TO_ROTATE;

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
        telemetry.addLine("Route: start tag shot, wall, intake, second shot, park.");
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
        aprilTagSearchTimer.reset();
        try {
            // Repeat until stopped or the FINISHED enum step has been reached.
            while (opModeIsActive() && step != AutoStep.FINISHED) {
                // Updates Pedro's localization and applies the current follower output.
                drive.update();

                // Get the newest camera result; null is possible if the camera is not ready.
                LLResult result = limelight.pollLatestResult();
                List<LLResultTypes.FiducialResult> fiducials =
                        result == null ? null : result.getFiducialResults();
                aprilTagCount = countRedTags(fiducials);
                // Only trust current, valid results containing a Red-alliance AprilTag.
                if (isFreshAprilTagResult(result)) {
                    // AprilTags provide target bearing/range for aiming only; Pedro controls path pose.
                    updateTarget(fiducials);
                    aprilTagVisible = hasTarget(fiducials);
                } else {
                    // Do not continue aiming from a stale or missing camera result.
                    aprilTagVisible = false;
                    lastTargetX = Double.NaN;
                    lastTargetRangeInches = Double.NaN;
                }

                if (aprilTagVisible) {
                    aprilTagSeenDuringSearch = true;
                }
                if (aprilTagSearchTimer.milliseconds() >= APRILTAG_SEARCH_TIMEOUT_MS
                        && !aprilTagSeenDuringSearch
                        && !noTagFallbackActive
                        && step != AutoStep.DRIVE_TO_PARK
                        && step != AutoStep.FINISHED) {
                    startNoTagFallbackRoute();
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
        updateIntakeShutdown();
        switch (step) {
            // Wait at the starting pose, aim at a visible tag, and fire.
            case FIND_TAG_AT_START:
                if (aprilTagVisible && !Double.isNaN(lastTargetX)) {
                    nextRouteStep = AutoStep.DRIVE_TO_ROTATE;
                    advanceTo(AutoStep.AIM_AT_GOAL);
                }
                break;
            // Follow driveToRotate after the starting shot.
            case DRIVE_TO_ROTATE:
                followPath(
                        noTagFallbackActive ? pathToRotateFromCurrentPose() : pathToRotate(),
                        noTagFallbackActive ? AutoStep.DRIVE_TO_PARK : AutoStep.DRIVE_TO_WALL
                );
                break;
            // Follow driveToWall.
            case DRIVE_TO_WALL:
                followPath(pathToWall(), AutoStep.DRIVE_TO_INTAKE);
                break;
            // Start intake after reaching the wall, then follow driveToIntake.
            case DRIVE_TO_INTAKE:
                if (!stepInitialized) {
                    intake.runIn();
                    stepInitialized = true;
                    Pose intakeStart = drive.pose();
                    driveToIntakePausePoint = new Pose(
                            intakeStart.x()
                                    + (driveToIntake.x() - intakeStart.x())
                                    * DRIVE_TO_INTAKE_PAUSE_FRACTION,
                            intakeStart.y()
                                    + (driveToIntake.y() - intakeStart.y())
                                    * DRIVE_TO_INTAKE_PAUSE_FRACTION,
                            intakeStart.heading()
                    );
                }
                followPath(
                        pathToIntake(
                                driveToIntakePausePoint,
                                DRIVE_TO_INTAKE_FIRST_SEGMENT_SPEED_SCALE
                        ),
                        AutoStep.WAIT_DURING_INTAKE
                );
                break;
            case WAIT_DURING_INTAKE:
                if (stepTimer.milliseconds() >= INTAKE_MIDPOINT_PAUSE_MS) {
                    advanceTo(AutoStep.DRIVE_TO_INTAKE_END);
                }
                break;
            case DRIVE_TO_INTAKE_END:
                followPath(
                        pathToIntake(
                                driveToIntake,
                                DRIVE_TO_INTAKE_FINAL_SEGMENT_SPEED_SCALE
                        ),
                        AutoStep.WAIT_AFTER_INTAKE
                );
                break;
            case WAIT_AFTER_INTAKE:
                if (stepTimer.milliseconds() >= INTAKE_ENDPOINT_PAUSE_MS) {
                    advanceTo(AutoStep.DRIVE_TO_SHOOT2_THROUGH1);
                }
                break;
            // Follow driveToShoot2 through its intermediate points.
            case DRIVE_TO_SHOOT2_THROUGH1:
                followPath(pathShoot2Through1(), AutoStep.DRIVE_TO_SHOOT2_THROUGH2);
                break;
            case DRIVE_TO_SHOOT2_THROUGH2:
                followPath(pathShoot2Through2(), AutoStep.DRIVE_TO_SHOOT2_THROUGH3);
                break;
            case DRIVE_TO_SHOOT2_THROUGH3:
                followPath(pathShoot2Through3(), AutoStep.FIND_TAG_AT_SHOOT2);
                break;
            // At the end of driveToShoot2, aim and shoot if a tag is found.
            case FIND_TAG_AT_SHOOT2:
                if (aprilTagVisible && !Double.isNaN(lastTargetX)) {
                    nextRouteStep = AutoStep.DRIVE_TO_PARK;
                    advanceTo(AutoStep.AIM_AT_GOAL);
                } else if (stepTimer.milliseconds() >= AIM_TIMEOUT_MS) {
                    advanceTo(AutoStep.DRIVE_TO_PARK);
                }
                break;
            // Aim using the latest fresh AprilTag result.
            case AIM_AT_GOAL:
                aimAtGoal();
                break;
            // Shoot only while a fresh AprilTag remains visible and is in range.
            case SHOOT_AT_GOAL:
                shootFor(GOAL_SHOT_TIME_MS, SHOOTER_TARGET_VELOCITY);
                break;
            // Follow driveToPark after the second shot, or if no tag is found.
            case DRIVE_TO_PARK:
                followPath(
                        parkFromCurrentPose ? pathToParkFromCurrentPose() : pathToPark(),
                        AutoStep.FINISHED
                );
                break;
            // Put any final stop/cleanup action here if you add one.
            case FINISHED:
                drive.follower().stop();
                break;
        }
    }

    private void startNoTagFallbackRoute() {
        drive.follower().stop();
        stopMechanisms();
        intakeShutdownPending = false;
        parkFromCurrentPose = true;
        noTagFallbackActive = true;
        advanceTo(AutoStep.DRIVE_TO_ROTATE);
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
        // Stop the shot if no matching-team AprilTag remains in the current frame.
        if (step == AutoStep.SHOOT_AT_GOAL && !aprilTagVisible) {
            stopShooting();
            advanceTo(nextRouteStep);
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
            advanceTo(nextRouteStep);
        }
    }

    // Turns in place to center the nearest visible AprilTag when it is in shooting range.
    private void aimAtGoal() {
        // If no tag is visible, skip this shot and follow the saved route.
        if (!aprilTagVisible || Double.isNaN(lastTargetX)) {
            drive.follower().stop();
            advanceTo(nextRouteStep);
            return;
        }

        // Avoid stalling the route; fire if the tag remains visible after the aim timeout.
        if (stepTimer.milliseconds() >= AIM_TIMEOUT_MS) {
            drive.follower().stop();
            advanceTo(aprilTagVisible ? AutoStep.SHOOT_AT_GOAL : nextRouteStep);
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

    // Selects the nearest matching-team tag when range is available, otherwise the first matching-team tag.
    private void updateTarget(List<LLResultTypes.FiducialResult> tags) {
        lastTargetX = Double.NaN;
        lastTargetRangeInches = Double.NaN;
        for (LLResultTypes.FiducialResult tag : tags) {
            if (tag == null) {
                continue;
            }
            int tagId = tag.getFiducialId();
            if (!isRedTagId(tagId)) {
                continue;
            }
            double targetX = tag.getTargetXDegreesNoCrosshair();
            Pose3D tagPose = tag.getTargetPoseCameraSpace();
            double range = Double.NaN;
            if (tagPose != null && tagPose.getPosition() != null) {
                Position position = tagPose.getPosition().toUnit(DistanceUnit.INCH);
                range = Math.sqrt(
                        position.x * position.x
                                + position.y * position.y
                                + position.z * position.z
                );
            }

            if (Double.isNaN(lastTargetX)
                    || (!Double.isNaN(range)
                    && (Double.isNaN(lastTargetRangeInches) || range < lastTargetRangeInches))) {
                lastTargetX = targetX;
                lastTargetRangeInches = range;
            }
        }
    }

    // Returns true when the frame contains at least one tag from the Red alliance block.
    private boolean hasTarget(List<LLResultTypes.FiducialResult> tags) {
        if (tags == null) {
            return false;
        }
        for (LLResultTypes.FiducialResult tag : tags) {
            if (tag == null) {
                continue;
            }
            int tagId = tag.getFiducialId();
            if (isRedTagId(tagId)) {
                return true;
            }
        }
        return false;
    }

    private boolean isRedTagId(int tagId) {
        return tagId >= RED_TAG_ID_MIN && tagId <= RED_TAG_ID_MAX;
    }

    private int countRedTags(List<LLResultTypes.FiducialResult> tags) {
        if (tags == null) {
            return 0;
        }
        int count = 0;
        for (LLResultTypes.FiducialResult tag : tags) {
            if (tag != null && isRedTagId(tag.getFiducialId())) {
                count++;
            }
        }
        return count;
    }

    // Rejects missing, invalid, stale, or frames without a Red-alliance AprilTag.
    private boolean isFreshAprilTagResult(LLResult result) {
        return result != null
                && result.isValid()
                && result.getStaleness() <= MAX_LIMELIGHT_STALENESS_MS
                && hasTarget(result.getFiducialResults());
    }

    // Changes the active enum step and resets one-time action/path state.
    private void advanceTo(AutoStep nextStep) {
        // Stop leftover shooter outputs before entering another state.
        stopShooting();
        if (nextStep == AutoStep.DRIVE_TO_SHOOT2) {
            intakeShutdownPending = true;
            intakeShutdownTimer.reset();
        }
        if (!isIntakeRouteStep(nextStep) && !intakeShutdownPending) {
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

    private boolean isIntakeRouteStep(AutoStep candidate) {
        switch (candidate) {
            case DRIVE_TO_INTAKE:
            case WAIT_DURING_INTAKE:
            case DRIVE_TO_INTAKE_END:
            case WAIT_AFTER_INTAKE:
            case DRIVE_TO_SHOOT2_THROUGH1:
            case DRIVE_TO_SHOOT2_THROUGH2:
            case DRIVE_TO_SHOOT2_THROUGH3:
            case DRIVE_TO_SHOOT2_THROUGH4:
            case DRIVE_TO_SHOOT2_THROUGH5:
            case DRIVE_TO_SHOOT2_THROUGH6:
            case DRIVE_TO_SHOOT2_THROUGH7:
            case DRIVE_TO_SHOOT2:
                return true;
            default:
                return false;
        }
    }

    private void updateIntakeShutdown() {
        if (intakeShutdownPending
                && intakeShutdownTimer.milliseconds() >= INTAKE_SHUTDOWN_DELAY_MS) {
            intake.stop();
            intakeShutdownPending = false;
        }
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
        telemetry.addData("Path following", drive.follower().following());
        telemetry.addData("Path endpoint distance", "%.1f in", drive.distanceToEndpoint());
        telemetry.addData("AprilTag visible", aprilTagVisible);
        telemetry.addData("AprilTag count", aprilTagCount);
        telemetry.addData("AprilTag X error", Double.isNaN(lastTargetX) ? "No tag" : "%.1f deg", lastTargetX);
        telemetry.addData("Nearest tag range", Double.isNaN(lastTargetRangeInches)
                        ? "Unknown" : "%.1f in (shoot within %.1f in)",
                lastTargetRangeInches, SHOOTING_RANGE_INCHES);
        telemetry.addData("Shooter velocity", "%.0f", shooter.velocity());
        telemetry.addData("Limelight", limelight.isReady() ? "Ready" : limelight.error());
        telemetry.update();
    }

    // Path from the starting pose to driveToRotate.
    private Path pathToRotate() {
        return Paths.line(start, driveToRotate).tangent();
    }

    private Path pathToRotateFromCurrentPose() {
        return Paths.line(drive.pose(), driveToRotate).tangent();
    }

    // Path from driveToRotate to driveToWall.
    private Path pathToWall() {
        return Paths.line(driveToWallStart, driveToWall).tangent();
    }

    // Path from driveToWall to driveToIntake.
    private Path pathToIntake(Pose target, double speedScale) {
        return Paths.line(drive.pose(), target)
                .tangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(speedScale));
    }

    private Path pathShoot2Through1() {
        return Paths.line(driveToShoot2Start, driveToShoot2Through1).tangent();
    }

    private Path pathShoot2Through2() {
        return Paths.line(driveToShoot2Through1, driveToShoot2Through2).tangent();
    }

    private Path pathShoot2Through3() {
        return Paths.line(driveToShoot2Through2, driveToShoot2).constant(driveToShoot2);
    }

    private Path pathToPark() {
        return Paths.line(driveToParkStart, driveToPark).constant(driveToPark);
    }

    private Path pathToParkFromCurrentPose() {
        return Paths.line(drive.pose(), driveToPark).constant(driveToPark);
    }

    // Keeps a calculated motor command between its lower and upper limits.
    private static double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }
}