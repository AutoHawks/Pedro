package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.AutoShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PedroDriveSubsystem;

@Autonomous(name = "lowSideRightRed", group = "Autonomous")
public class lowSideRightRed extends LinearOpMode {
    private PedroDriveSubsystem drive;
    private AutoShooterSubsystem shooter;
    private final ElapsedTime shootingDelayTimer = new ElapsedTime();
    private boolean shooterIntakeRunning;

    // Same shooting settings and variable names as the other routines.
    // Delay at the start of auto (milliseconds). 5000 = 5 seconds.
    private static final long START_DELAY_MS = 8000;
    private static final long SHOOTING_DELAY_MS = 10000;
    private static final double LAUNCHER_TARGET_VELOCITY = 1125;
    private static final double LAUNCHER_MIN_VELOCITY = 1075;
    // Shooter intake runs at fixed 0.5 power.


    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.1737, 131.5864, 90);
    private final Pose point1 = poseFactory.of(46.7108, 107.173, 90);
    private final Pose point2 = poseFactory.of(10.8684, 96.7187, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(drive.follower(), path1()),
                follow(drive.follower(), path2())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        drive = PedroDriveSubsystem.primary(hardwareMap);
        shooter = new AutoShooterSubsystem(hardwareMap);
        stopShooter();

        drive.setPose(start);
        drive.update();

        waitForStart();

        if (!opModeIsActive()) {
            return;
        }

        sleep(START_DELAY_MS);
        if (!opModeIsActive()) {
            return;
        }

        // Shoot at the start, then run the path sequence.
        shootPreload();
        if (!opModeIsActive()) {
            stopShooter();
            return;
        }

        schedule(autoRoutine());

        while (opModeIsActive()) {
            drive.update();
            Scheduler.execute();

            telemetry.addData("x", drive.pose().x());
            telemetry.addData("y", drive.pose().y());
            telemetry.addData("heading", drive.pose().heading());

            if (drive.hasCurrentPath()) {
                telemetry.addData("Current path distance remaining", drive.distanceToEndpoint());
                telemetry.addData("Path number", drive.pathIndex());
            }

            telemetry.update();
        }

        stopShooter();
    }

    // Spins up the shooter, then once it is at speed runs the shooter intake motor
    // continuously until the shooting delay is over. The delay is counted from the start of
    // spin-up.
    private void shootPreload() {
        try {
            shootingDelayTimer.reset();
            shooterIntakeRunning = false;

            while (opModeIsActive() && shootingDelayTimer.milliseconds() < SHOOTING_DELAY_MS) {
                shooter.setVelocity(LAUNCHER_TARGET_VELOCITY);

                if (!shooterIntakeRunning && shooter.velocity() >= LAUNCHER_MIN_VELOCITY) {
                    shooter.runShooterIntake();
                    shooterIntakeRunning = true;
                }

                telemetry.addData("Shooting", shooterIntakeRunning ? "Feeding" : "Spinning up");
                telemetry.addData("Shooter velocity", shooter.velocity());
                telemetry.update();
                idle();
            }
        } finally {
            stopShooter();
        }
    }

    private void stopShooter() {
        shooter.stop();
        shooterIntakeRunning = false;
    }

    public Path path1() {
        return Paths.line(start, point1).constant(point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).constant(point2);
    }
}