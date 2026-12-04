package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PinpointOdometrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterIntakeSubsystem;
import com.pedropathing.math.Pose;

@TeleOp(name = "pidShooter")
public class pidShooter extends LinearOpMode {
    @Override
    public void runOpMode() {
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        PinpointOdometrySubsystem odometry = new PinpointOdometrySubsystem(
                hardwareMap,
                Constants.localizerConfig
        );
        odometry.setPose(Pose.zero());
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        ShooterIntakeSubsystem transfer = new ShooterIntakeSubsystem(hardwareMap);
        shooter.configureVelocityControl();

        ElapsedTime runtime = new ElapsedTime();
        boolean transferOn = false;

        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();
        runtime.reset();

        try {
            while (opModeIsActive()) {
                if (gamepad1.xWasPressed()) {
                    shooter.setVelocity(1100);
                } else if (gamepad1.aWasPressed()) {
                    shooter.setVelocity(0);
                }

                if (gamepad1.y) {
                    intake.runIn();
                } else if (gamepad1.b) {
                    intake.stop();
                }

                if (gamepad1.leftBumperWasPressed()) {
                    transferOn = !transferOn;
                    if (transferOn) {
                        transfer.run();
                    } else {
                        transfer.stop();
                    }
                }

                DriveSubsystem.WheelPowers powers = drive.drive(
                        -gamepad1.left_stick_y,
                        gamepad1.left_stick_x,
                        gamepad1.right_stick_x
                );
                odometry.update();
                Pose position = odometry.pose();

                telemetry.addData("Shooter Velocity", shooter.velocity());
                telemetry.addData("X Position", "%.1f in", position.x());
                telemetry.addData("Y Position", "%.1f in", position.y());
                telemetry.addData("Status", "Run Time: " + runtime);
                telemetry.addData("Front left/Right",
                        JavaUtil.formatNumber(powers.frontLeft, 4, 2) + ", "
                                + JavaUtil.formatNumber(powers.frontRight, 4, 2));
                telemetry.addData("Back left/Right",
                        JavaUtil.formatNumber(powers.backLeft, 4, 2) + ", "
                                + JavaUtil.formatNumber(powers.backRight, 4, 2));
                telemetry.update();
            }
        } finally {
            drive.stop();
            shooter.stop();
            intake.stop();
            transfer.stop();
        }
    }
}
