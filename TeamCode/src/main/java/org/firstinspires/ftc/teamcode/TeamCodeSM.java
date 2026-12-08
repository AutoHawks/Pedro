
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterIntakeSubsystem;

@TeleOp(name = "TeamCodeSM (Fixed)")
public class TeamCodeSM extends LinearOpMode {

    private DriveSubsystem drive;
    private ShooterSubsystem shooter;
    private IntakeSubsystem intake;
    private ShooterIntakeSubsystem shooterIntake;

    private ElapsedTime launchTime;
    private ElapsedTime shotTimer;
    private ElapsedTime shooterIntakeTimer;

    private static final double LAUNCHER_TARGET_VELOCITY = 1150;
    private static final double LAUNCHER_MIN_VELOCITY = 1075;

    private static final double TIME_BETWEEN_SHOTS = 2.0;
    private static final double SHOOTER_INTAKE_TIME = 2;
    private static final double SPINUP_TIMEOUT = 5.0;

    private static final int SHOTS_TO_FIRE = 4;

    private enum LaunchState {
        IDLE,
        SPIN_UP,
        LAUNCH,
        LAUNCHING,
        WAIT_BETWEEN_SHOTS
    }

    private LaunchState launchState = LaunchState.IDLE;

    private int shotsRemaining = SHOTS_TO_FIRE;

    @Override
    public void runOpMode() {

        // Hardware initialization

        drive = new DriveSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        shooterIntake = new ShooterIntakeSubsystem(hardwareMap);

        // Initialize timers

        launchTime = new ElapsedTime();
        shotTimer = new ElapsedTime();
        shooterIntakeTimer = new ElapsedTime();

        // Drivetrain directions

        shooter.configureVelocityControl();

        // Set all mechanisms to zero

        stopShooter();
        stopIntake();

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        launchTime.reset();

        try {

            while (opModeIsActive()) {

                // --------------------------------
                // DRIVETRAIN
                // --------------------------------

                double axial = -gamepad1.left_stick_y;
                double lateral = gamepad1.left_stick_x;
                double yaw = gamepad1.right_stick_x;

                DriveSubsystem.WheelPowers powers = drive.drive(axial, lateral, yaw);
                double leftFrontPower = powers.frontLeft;
                double rightFrontPower = powers.frontRight;
                double leftRearPower = powers.backLeft;
                double backRightPower = powers.backRight;

                // --------------------------------
                // INTAKE CONTROLS
                // --------------------------------

                if (gamepad1.y) {

                    intake.runIn();

                }
                if (gamepad1.b) {

                    stopIntake();

                }

                // --------------------------------
                // SHOOTER CONTROLS
                // --------------------------------

                if (gamepad1.right_bumper) {
                    // Start shooting when the bumper is pressed.
                    // The state machine prevents restarting while
                    // the current sequence is running.
                }

                if (gamepad1.rightBumperWasPressed()) {

                    if (launchState == LaunchState.IDLE) {

                        shotsRemaining = SHOTS_TO_FIRE;

                        launchState = LaunchState.SPIN_UP;

                        shotTimer.reset();
                        launchTime.reset();
                    }
                }

                updateShooter();

                // --------------------------------
                // TELEMETRY
                // --------------------------------

                telemetry.addData("Status", "Running");
                telemetry.addData("Runtime", launchTime.seconds());

                telemetry.addData(
                        "Shooter Velocity",
                        shooter.velocity()
                );

                telemetry.addData(
                        "Shooter State",
                        launchState
                );

                telemetry.addData(
                        "Shots Remaining",
                        shotsRemaining
                );

                telemetry.addData(
                        "Front Left / Right",
                        "%.2f / %.2f",
                        leftFrontPower,
                        rightFrontPower
                );

                telemetry.addData(
                        "Back Left / Right",
                        "%.2f / %.2f",
                        leftRearPower,
                        backRightPower
                );

                telemetry.update();
            }

        } finally {

            // Stop everything when OpMode ends

            stopShooter();
            stopIntake();

            drive.stop();
        }
    }

    // --------------------------------
    // SHOOTER STATE MACHINE
    // --------------------------------

    private void updateShooter() {

        switch (launchState) {

            case IDLE:

                shooterIntake.stop();

                break;

            case SPIN_UP:

                shooter.setVelocity(LAUNCHER_TARGET_VELOCITY);

                if (shooter.velocity() >= LAUNCHER_MIN_VELOCITY) {

                    launchState = LaunchState.LAUNCH;

                } else if (shotTimer.seconds() > SPINUP_TIMEOUT) {

                    stopShooter();

                    launchState = LaunchState.IDLE;

                    telemetry.addData(
                            "Shooter Warning",
                            "Flywheel failed to reach target speed"
                    );
                }

                break;

            case LAUNCH:

                shooterIntake.run();

                shooterIntakeTimer.reset();

                launchState = LaunchState.LAUNCHING;

                break;

            case LAUNCHING:

                if (shooterIntakeTimer.seconds() >= SHOOTER_INTAKE_TIME) {

                    shooterIntake.stop();

                    shotsRemaining--;

                    if (shotsRemaining > 0) {

                        shotTimer.reset();

                        launchState = LaunchState.WAIT_BETWEEN_SHOTS;

                    } else {

                        stopShooter();

                        launchState = LaunchState.IDLE;
                    }
                }

                break;

            case WAIT_BETWEEN_SHOTS:

                shooter.setVelocity(LAUNCHER_TARGET_VELOCITY);

                if (shotTimer.seconds() >= TIME_BETWEEN_SHOTS) {

                    launchState = LaunchState.SPIN_UP;

                    shotTimer.reset();
                }

                break;
        }
    }

    // --------------------------------
    // INTAKE FUNCTIONS
    // --------------------------------

    private void stopIntake() {

        intake.stop();
    }

    // --------------------------------
    // SHOOTER FUNCTIONS
    // --------------------------------

    private void stopShooter() {

        shooter.stop();

        shooterIntake.stop();
    }

}
