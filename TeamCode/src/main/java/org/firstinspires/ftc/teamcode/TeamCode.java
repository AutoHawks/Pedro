package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterIntakeSubsystem;

/**
 * Driver-controlled robot OpMode for a four-wheel drivetrain and a two-stage launcher system.
 *
 * <p>This opmode coordinates driver input and launcher behavior through the reusable robot
 * subsystems.</p>
 */
@TeleOp(name = "TeamCode (Blocks to Java)")
public class TeamCode extends LinearOpMode {

    private DriveSubsystem drive;
    private ShooterSubsystem shooter;
    private IntakeSubsystem intake;
    private ShooterIntakeSubsystem shooterIntake;

    // Timer used to measure how long the launcher has been active while firing.
    ElapsedTime launchTime;

    // Autonomous/launcher state names used by the state machines below.
    String LAUNCH_BALLS;
    String IDLE;
    int LAUNCHER_TARGET_VELOCITY;
    String WAIT_FOR_LAUNCH;
    String SPIN_UP;
    int LAUNCHER_MIN_VELOCITY;
    String DRIVING_AWAY_FROM_GOAL;
    String LAUNCH;
    String launchState;
    String LAUNCHING;
    int TIME_BETWEEN_SHOTS;

    // Timers used to pace the shot cycle and shooter intake.
    ElapsedTime shotTimer;
    ElapsedTime shooterIntakeTimer;

    // High-level action requested by the driver during teleop or the autonomous mini-sequence.
    String autoStateMachine;

    // Number of shots left to fire before the launcher stops and the robot drives away.
    int ShotsToFire;

    /**
     * This OpMode illustrates driving a 4-motor Omni-Directional (or Holonomic) robot.
     * This code will work with either a Mecanum-Drive or an X-Drive train.
     * Note that a Mecanum drive must display an X roller-pattern when viewed from above.
     *
     * Also note that it is critical to set the correct rotation direction for each motor. See details below.
     *
     * Holonomic drives provide the ability for the robot to move in three axes (directions) simultaneously.
     * Each motion axis is controlled by one Joystick axis.
     *
     * 1) Axial -- Driving forward and backward -- Left-joystick Forward/Backward
     * 2) Lateral -- Strafing right and left -- Left-joystick Right and Left
     * 3) Yaw -- Rotating Clockwise and counter clockwise -- Right-joystick Right and Left
     *
     * This code is written assuming that the right-side motors need to be reversed for the robot to drive forward.
     * When you first test your robot, if it moves backward when you push the left stick forward, then you must flip
     * the direction of all 4 motors (see code below).
     */
    @Override
    public void runOpMode() {
        // Runtime and joystick variables are created here so the loop can calculate movement every cycle.
        ElapsedTime runtime;
        float axial;
        float lateral;
        float yaw;
        float leftFrontPower;
        float rightFrontPower;
        float leftRearPower;
        float backRightPower;

        // Grab the hardware from the Driver Station robot configuration using the names assigned in the FTC app.
        drive = new DriveSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        shooterIntake = new ShooterIntakeSubsystem(hardwareMap);

        // These helper methods establish the match states and tuneable constants used by the launcher logic.
        createAutoStateMachine();
        createLaunchStateMachine();
        createVariables();
        shooter.configureVelocityControl();
        runtime = new ElapsedTime();
        // ########################################################################################
        // !!! IMPORTANT Drive Information. Test your motor directions. !!!!!
        // ########################################################################################
        //
        // Most robots need the motors on one side to be reversed to drive forward.
        // The motor reversals shown here are for a "direct drive" robot
        // (the wheels turn the same direction as the motor shaft).
        //
        // If your robot has additional gear reductions or uses a right-angled drive, it's important to ensure
        // that your motors are turning in the correct direction. So, start out with the reversals here, BUT
        // when you first test your robot, push the left joystick forward and observe the direction the wheels turn.
        //
        // Reverse the direction (flip FORWARD <-> REVERSE ) of any wheel that runs backward.
        // Keep testing until ALL the wheels move the robot forward when you push the left joystick forward.
        // <--- Click blue icon to see important note re. testing motor directions.
        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();
        runtime.reset();
        // Run until the end of the match (driver presses STOP)
        if (opModeIsActive()) {
            while (opModeIsActive()) {
                // Simple state machine for firing a burst at the goal.
                if (autoStateMachine.equals(LAUNCH_BALLS)) {
                    launch(true);
                    autoStateMachine = WAIT_FOR_LAUNCH;
                } else if (autoStateMachine.equals(WAIT_FOR_LAUNCH)) {
                    if (launch(false)) {
                        ShotsToFire += -1;
                        if (ShotsToFire > 0) {
                            autoStateMachine = LAUNCH_BALLS;
                        } else {
                            shooter.setVelocity(0);
                            autoStateMachine = DRIVING_AWAY_FROM_GOAL;
                        }
                    }
                }

                // Driver controls for the intake and launcher in teleop.
                if (gamepad1.y) {
                    intake.runIn();
                } else if (gamepad1.b) {
                    intake.stop();
                } else if (gamepad1.x) {
                    shooter.setVelocity(1150);
                    shooterIntake.run();
                } else if (gamepad1.a) {
                    shooter.setVelocity(0);
                    shooterIntake.stop();
                }

                telemetry.addData("Launch State", launchState);
                telemetry.addData("Launcher Motor Velocity", shooter.velocity());
                telemetry.addData("Launch time", launchTime);

                // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
                // Note: pushing stick forward gives negative value.
                axial = -gamepad1.left_stick_y;
                lateral = gamepad1.left_stick_x;
                yaw = gamepad1.right_stick_x;

                // Combine the joystick inputs into each wheel command for mecanum drive.
                // The values are assigned for each wheel and then normalized so no wheel exceeds 100% power.
                DriveSubsystem.WheelPowers powers = drive.drive(axial, lateral, yaw);
                leftFrontPower = (float) powers.frontLeft;
                rightFrontPower = (float) powers.frontRight;
                leftRearPower = (float) powers.backLeft;
                backRightPower = (float) powers.backRight;

                // Show the elapsed game time and wheel power for debugging in the Driver Station.
                telemetry.addData("Status", "Run Time: " + runtime);
                telemetry.addData("Front left/Right", JavaUtil.formatNumber(leftFrontPower, 4, 2) + ", " + JavaUtil.formatNumber(rightFrontPower, 4, 2));
                telemetry.addData("Back  left/Right", JavaUtil.formatNumber(leftRearPower, 4, 2) + ", " + JavaUtil.formatNumber(backRightPower, 4, 2));
                telemetry.update();
            }
        }
    }

    /**
     * Initializes the motor directions and braking behavior once all devices have been mapped.
     * This keeps the drivetrain responsive and makes the shooter operate with a stable PID loop.
     */
    /**
     * Stores the launcher and drivetrain tuning values used during the match.
     * These numbers are easy to adjust while testing without rewriting the control loop itself.
     */
    private void createVariables() {
        double DRIVE_SPEED;
        double ROTATE_SPEED;
        int WHEEL_DIAMETER_MM;
        double ENCODER_TICKS_PER_REV;
        double TICKS_PER_INCH;
        double TRACK_WIDTH_INCHES;
        int robotRotateAngle;
        double DRIVE_TOLERANCE;
        int holdSeconds;
        ElapsedTime driveTimer;

        launchTime = new ElapsedTime();
        LAUNCHER_TARGET_VELOCITY = 1150;
        LAUNCHER_MIN_VELOCITY = 1075;
        TIME_BETWEEN_SHOTS = 2;
        DRIVE_SPEED = 0.5;
        ROTATE_SPEED = 0.2;
        WHEEL_DIAMETER_MM = 96;
        ENCODER_TICKS_PER_REV = 537.7;
        TICKS_PER_INCH = ENCODER_TICKS_PER_REV / ((WHEEL_DIAMETER_MM * Math.PI) / 25.4);
        TRACK_WIDTH_INCHES = 15.9;
        ShotsToFire = 3;
        robotRotateAngle = 45;
        DRIVE_TOLERANCE = 0.5;
        holdSeconds = 1;
        shotTimer = new ElapsedTime();
        shooterIntakeTimer = new ElapsedTime();
        driveTimer = new ElapsedTime();
    }

    /**
     * Gives the higher-level bot logic readable names for the autonomous states used in the firing routine.
     */
    private void createAutoStateMachine() {
        String ROTATING;
        String DRIVING_OFF_LINE;
        String COMPLETE;

        LAUNCH_BALLS = "LAUNCH_BALLS";
        WAIT_FOR_LAUNCH = "WAIT_FOR_LAUNCH";
        DRIVING_AWAY_FROM_GOAL = "DRIVING_AWAY_FROM_GOAL";
        ROTATING = "ROTATING";
        DRIVING_OFF_LINE = "DRIVING_OFF_LINE";
        COMPLETE = "COMPLETE";
        autoStateMachine = LAUNCH_BALLS;
    }

    /**
     * Defines the shooter-controller states so the launcher can spin up, fire, and reset cleanly.
     */
    private void createLaunchStateMachine() {
        IDLE = "IDLE";
        SPIN_UP = "SPIN_UP";
        LAUNCH = "LAUNCH";
        LAUNCHING = "LAUNCHING";
        launchState = IDLE;
    }

    /**
     * A fallback drive helper that keeps the drivetrain moving in a simple arcade style.
     * This method is not currently used by the main teleop loop, but it remains useful for quick testing.
     */
    /**
     * Runs the shooter state machine.
     *
     * <p>When the launcher is idle, the method waits for a shot request. Once it receives one, the shooter
     * spins up, then runs the shooter intake motor briefly to feed a game piece before resetting.
     * The function returns true only when a full shot cycle has completed.</p>
     */
    private boolean launch(boolean shotRequested) {
        if (launchState.equals(IDLE)) {
            if (shotRequested == true) {
                launchState = SPIN_UP;
                shotTimer.reset();
            }
        } else if (launchState.equals(SPIN_UP)) {
            shooter.setVelocity(LAUNCHER_TARGET_VELOCITY);
            if (shooter.velocity() > LAUNCHER_MIN_VELOCITY) {
                launchState = LAUNCH;
            }
        } else if (launchState.equals(LAUNCH)) {
            shooterIntake.run();
            shooterIntakeTimer.reset();
            launchState = LAUNCHING;
        } else if (launchState.equals(LAUNCHING)) {
            if (shooterIntakeTimer.seconds() > 0.2) {
                shooterIntake.stop();
                if (shotTimer.seconds() > TIME_BETWEEN_SHOTS) {
                    launchState = IDLE;
                    if (true) {
                        return true;
                    }
                }
            }
        }
        return false;
    }
}