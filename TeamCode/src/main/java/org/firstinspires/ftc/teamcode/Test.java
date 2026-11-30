
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.paths.Path;

import static com.pedropathing.api.Paths.line;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "BioBuzz State Machine", group = "BioBuzz")

public class Test extends LinearOpMode {

    // ===============================
    // STATE MACHINE
    // ===============================

    enum State {
        LAUNCH,
        MOVE_TO_POLLEN,
        AIM_WITH_LIMELIGHT,
        INTAKE,
        PARK,
        FINISHED
    }

    // The state that controls which autonomous action runs next.
    State currentState = State.LAUNCH;

    // ===============================
    // HARDWARE
    // ===============================

    // Pedro Pathing follower used to track the robot along each path.
    Follower follower;

    // Limelight used to center the robot on the pollen target.
    Limelight3A limelight;

    // Shooter and intake motors.
    DcMotorEx shooter;

    DcMotorEx shooterIntake;

    // Mecanum motors for Limelight alignment
    DcMotor frontLeft;
    DcMotor frontRight;
    DcMotor backLeft;
    DcMotor backRight;

    // ===============================
    // POSES
    // Change these to match your field position
    // ===============================

    // Pose coordinates use degrees for the robot heading.
    PoseFactory poseFactory = PoseFactory.degrees();

    // Waypoints for the autonomous route.
    private final Pose start = poseFactory.of(58.1238, 9.1238, 90);
    private final Pose point1 = poseFactory.of(58.031, 22.8079, -90);
    private final Pose point2Start = poseFactory.of(58.031, 22.8079, 0);
    private final Pose point2 = poseFactory.of(13.7639, 22.7427, 0);
    private final Pose point3 = poseFactory.of(13.8123, 11.4452, -90);
    private final Pose point4 = poseFactory.of(13.7261, 95.4885, 0);


    // Paths generated from the waypoints during initialization.
    Path moveToPollen;
    Path moveToPark;

    // ===============================
    // TIMING
    // ===============================

    // Timestamp used to measure how long the current state has been active.
    long stateStartTime;

    // Time limits for the shooter launch, intake, and vision alignment states.
    static final long LAUNCH_TIME = 1500;
    static final long INTAKE_TIME = 2500;
    static final long AIM_TIMEOUT = 4000;

    // ===============================
    // LIMELIGHT SETTINGS
    // ===============================

    static final int YELLOW_PIPELINE = 0;

    // Proportional vision-turning gain and acceptable horizontal error.
    static final double TURN_KP = 0.02;
    static final double TX_TOLERANCE = 2.0;

    // Prevents vision corrections from turning the drivetrain too quickly.
    static final double MAX_TURN = 0.35;

    // ===============================
    // INITIALIZATION
    // ===============================

    @Override
    public void runOpMode() {

        // Pedro Pathing
        follower = Constants.create(hardwareMap);

        // Mechanisms
        shooter = hardwareMap.get(
                DcMotorEx.class, "shooter"
        );

        shooterIntake = hardwareMap.get(
                DcMotorEx.class, "shooterIntake"
        );

        // Drivetrain
        frontLeft = hardwareMap.get(
                DcMotor.class, "frontLeft"
        );

        frontRight = hardwareMap.get(
                DcMotor.class, "frontRight"
        );

        backLeft = hardwareMap.get(
                DcMotor.class, "backLeft"
        );

        backRight = hardwareMap.get(
                DcMotor.class, "backRight"
        );

        // Limelight 3A
        limelight = hardwareMap.get(
                Limelight3A.class, "limelight"
        );

        // Configure the camera before starting its polling loop.
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(YELLOW_PIPELINE);
        limelight.start();

        // Set motor directions as needed for your robot
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        // Configure the shooter for velocity-controlled operation.
        shooter.setDirection(DcMotor.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setVelocityPIDFCoefficients(300, 0, 0, 10);
        shooter.setVelocity(0);
        shooterIntake.setPower(0);

        // Set starting position
        follower.setPose(start);

        // Create Pedro paths
        moveToPollen = line(start, point1)
                .linear(start, point1);

        moveToPark = line(point3, point4)
                .linear(point3, point4);

        // Show readiness while waiting for the start command.
        telemetry.addLine("BioBuzz Initialized");
        telemetry.addLine("Ready to start");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // Begin state machine
        setState(State.LAUNCH);

        while (opModeIsActive() &&
                currentState != State.FINISHED) {

            // Run the state machine
            runStateMachine();

            // Telemetry
            telemetry.addData("Current State", currentState);
            telemetry.addData(
                    "Pedro X", follower.pose().x()
            );
            telemetry.addData(
                    "Pedro Y", follower.pose().y()
            );

            telemetry.update();
        }

        // Shut everything down
        stopRobot();

        limelight.stop();
    }

    // ===============================
    // STATE MACHINE CONTROL
    // ===============================

    // Change states and restart the timer for the new state.
    void setState(State newState) {
        currentState = newState;
        stateStartTime = System.currentTimeMillis();
    }

    // Return the elapsed time in the current state.
    long stateTime() {
        return System.currentTimeMillis() - stateStartTime;
    }

    void runStateMachine() {

        switch (currentState) {

            // -----------------------
            // LAUNCH
            // -----------------------

            case LAUNCH:

                // Run shooter
                // Run the shooter during the launch phase.
                shooter.setPower(1.0);

                if (stateTime() >= LAUNCH_TIME) {

                    shooter.setPower(0);

                    // Move to pollen area
                    follower.follow(moveToPollen);

                    setState(State.MOVE_TO_POLLEN);
                }

                break;

            // -----------------------
            // MOVE TO POLLEN
            // -----------------------

            case MOVE_TO_POLLEN:

                // Continue updating localization while following the path.
                follower.update();

                if (!follower.isBusy()) {

                    setState(State.AIM_WITH_LIMELIGHT);
                }

                break;

            // -----------------------
            // LIMELIGHT TARGETING
            // -----------------------

            case AIM_WITH_LIMELIGHT:

                if (aimAtPollen()) {

                    stopDrive();

                    setState(State.INTAKE);

                } else if (stateTime() > AIM_TIMEOUT) {

                    stopDrive();

                    // Continue safely if target is lost
                    setState(State.INTAKE);
                }

                break;

            // -----------------------
            // INTAKE
            // -----------------------

            case INTAKE:

                // Run the intake during the intake phase.
                shooterIntake.setPower(1.0);

                if (stateTime() >= INTAKE_TIME) {

                    shooterIntake.setPower(0);

                    follower.follow(moveToPark);

                    setState(State.PARK);
                }

                break;

            // -----------------------
            // PARK
            // -----------------------

            case PARK:

                // Finish the parking path before ending the routine.
                follower.update();

                if (!follower.isBusy()) {

                    setState(State.FINISHED);
                }

                break;

            // -----------------------
            // FINISHED
            // -----------------------

            case FINISHED:

                stopRobot();

                break;
        }
    }

    // ===============================
    // LIMELIGHT AIMING
    // ===============================

    boolean aimAtPollen() {

        // Read the latest camera result without blocking the state machine.
        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {

            stopDrive();

            telemetry.addLine("No pollen detected");

            return false;
        }

        double tx = result.getTx();

        telemetry.addData("Limelight TX", tx);

        // Target centered
        if (Math.abs(tx) <= TX_TOLERANCE) {

            stopDrive();

            return true;
        }

        // Proportional turning
        // Convert horizontal target error into a bounded turn command.
        double turn = tx * TURN_KP;

        turn = Math.max(
                -MAX_TURN,
                Math.min(MAX_TURN, turn)
        );

        // Turn in place
        driveRobot(0, 0, turn);

        return false;
    }

    // ===============================
    // MECANUM DRIVE
    // Used only while Pedro is not following a path
    // ===============================

    void driveRobot(
            double forward,
            double strafe,
            double turn
    ) {

        // Calculate each wheel command from the requested mecanum motion.
        double fl = forward + strafe + turn;
        double fr = forward - strafe - turn;
        double bl = forward - strafe + turn;
        double br = forward + strafe - turn;

        double max = Math.max(
                1.0,
                Math.max(
                        Math.max(Math.abs(fl), Math.abs(fr)),
                        Math.max(Math.abs(bl), Math.abs(br))
                )
        );

        frontLeft.setPower(fl / max);
        frontRight.setPower(fr / max);
        backLeft.setPower(bl / max);
        backRight.setPower(br / max);
    }

    void stopDrive() {

        // Stop every drivetrain motor before changing activities.
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }

    void stopRobot() {

        // Stop the drivetrain and every mechanism when the op mode ends.
        stopDrive();

        shooter.setPower(0);
        shooterIntake.setPower(0);
    }
}
