package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.JavaUtil;

/**
 * Driver-controlled robot OpMode for a four-wheel drivetrain and a two-stage launcher system.
 *
 * <p>This class handles teleop driving, intake control, and the launcher state machine used to
 * cycle balls through the shooter. The logic is intentionally kept in one file so it can be tuned
 * quickly during live testing on the field.</p>
 */
@TeleOp(name = "TeamCode (Blocks to Java)")
public class TeamCode extends LinearOpMode {

    // Drive motors that control the chassis motion.
    private DcMotor leftRear;
    private DcMotor leftFront;
    private DcMotor rightRear;
    private DcMotor rightFront;

    // Mechanisms that intake and fire the game balls.
    private DcMotor shooter;
    private DcMotor intake;
    private CRServo intakeServoL;
    private CRServo intakeServoR;
    private CRServo shooterServo;
    private CRServo shooterServo2;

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

    // Timers used to pace the shot cycle and to keep the feeder servo open for the correct duration.
    ElapsedTime shotTimer;
    ElapsedTime FeederTimer;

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
        double max;

        // Grab the hardware from the Driver Station robot configuration using the names assigned in the FTC app.
        leftRear = hardwareMap.get(DcMotor.class, "leftRear");
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightRear = hardwareMap.get(DcMotor.class, "rightRear");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        shooter = hardwareMap.get(DcMotor.class, "shooter");
        intake = hardwareMap.get(DcMotor.class, "intake");
        intakeServoL = hardwareMap.get(CRServo.class, "intakeServoL");
        intakeServoR = hardwareMap.get(CRServo.class, "intakeServoR");
        shooterServo = hardwareMap.get(CRServo.class, "shooterServo");
        shooterServo2 = hardwareMap.get(CRServo.class, "shooterServo2");

        // These helper methods establish the match states and tuneable constants used by the launcher logic.
        createAutoStateMachine();
        createLaunchStateMachine();
        createVariables();
        intiMotors();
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
        leftRear.setDirection(DcMotor.Direction.REVERSE);
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        rightRear.setDirection(DcMotor.Direction.FORWARD);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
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
                            ((DcMotorEx) shooter).setVelocity(0);
                            autoStateMachine = DRIVING_AWAY_FROM_GOAL;
                        }
                    }
                }

                // Driver controls for the intake and launcher in teleop.
                if (gamepad1.y) {
                    intake.setPower(-1);
                    intakeServoL.setPower(1);
                    intakeServoR.setPower(-1);
                } else if (gamepad1.b) {
                    intake.setPower(0);
                    intakeServoL.setPower(0);
                    intakeServoR.setPower(0);
                } else if (gamepad1.x) {
                    ((DcMotorEx) shooter).setVelocity(1300);
                    shooterServo.setPower(-1);
                    shooterServo2.setPower(1);
                } else if (gamepad1.a) {
                    ((DcMotorEx) shooter).setVelocity(0);
                    shooterServo.setPower(0);
                    shooterServo2.setPower(0);
                }

                telemetry.addData("Launch State", launchState);
                telemetry.addData("Launcher Motor Velocity", ((DcMotorEx) shooter).getVelocity());
                telemetry.addData("Launch time", launchTime);

                // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
                // Note: pushing stick forward gives negative value.
                axial = -gamepad1.left_stick_y;
                lateral = -gamepad1.left_stick_x;
                yaw = gamepad1.right_stick_x;

                // Combine the joystick inputs into each wheel command for mecanum drive.
                // The values are assigned for each wheel and then normalized so no wheel exceeds 100% power.
                leftFrontPower = axial + lateral + yaw;
                rightFrontPower = (axial - lateral) - yaw;
                leftRearPower = (axial - lateral) + yaw;
                backRightPower = (axial + lateral) - yaw;
                max = JavaUtil.maxOfList(JavaUtil.createListWith(Math.abs(leftFrontPower), Math.abs(rightFrontPower), Math.abs(leftRearPower), Math.abs(backRightPower)));
                if (max > 1) {
                    leftFrontPower = (float) (leftFrontPower / max);
                    rightFrontPower = (float) (rightFrontPower / max);
                    leftRearPower = (float) (leftRearPower / max);
                    backRightPower = (float) (backRightPower / max);
                }

                // Send the final power commands to the drivetrain motors.
                leftRear.setPower(leftFrontPower);
                rightRear.setPower(rightFrontPower);
                leftFront.setPower(leftRearPower);
                rightFront.setPower(backRightPower);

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
    private void intiMotors() {
        shooter.setDirection(DcMotor.Direction.FORWARD);
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftRear.setDirection(DcMotor.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setPower(0);
        ((DcMotorEx) shooter).setVelocityPIDFCoefficients(300, 0, 0, 10);
    }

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
        LAUNCHER_TARGET_VELOCITY = 1125;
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
        FeederTimer = new ElapsedTime();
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
    private void arcadeDrive(double forward, double rotate) {
        leftFront.setPower(forward + rotate);
        leftRear.setPower(forward + rotate);
        rightFront.setPower(forward + rotate);
        rightRear.setPower(forward + rotate);
    }

    /**
     * Runs the shooter state machine.
     *
     * <p>When the launcher is idle, the method waits for a shot request. Once it receives one, the shooter
     * spins up, pauses the feeder, and then opens the servo for a short time to release a ball before resetting.
     * The function returns true only when a full shot cycle has completed.</p>
     */
    private boolean launch(boolean shotRequested) {
        if (launchState.equals(IDLE)) {
            if (shotRequested == true) {
                launchState = SPIN_UP;
                shotTimer.reset();
            }
        } else if (launchState.equals(SPIN_UP)) {
            ((DcMotorEx) shooter).setVelocity(LAUNCHER_TARGET_VELOCITY);
            if (((DcMotorEx) shooter).getVelocity() > LAUNCHER_MIN_VELOCITY) {
                launchState = LAUNCH;
            }
        } else if (launchState.equals(LAUNCH)) {
            shooterServo.setPower(1);
            shooterServo2.setPower(1);
            FeederTimer.reset();
            launchState = LAUNCHING;
        } else if (launchState.equals(LAUNCHING)) {
            if (FeederTimer.seconds() > 0.2) {
                shooterServo.setPower(0);
                shooterServo.setPower(0);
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