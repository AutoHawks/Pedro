package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.teamcode.subsystems.BlockerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterIntakeSubsystem;

@TeleOp(name = "pidShooter2p")
public class pidShooter2p extends LinearOpMode {
    @Override
    public void runOpMode() {
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        ShooterIntakeSubsystem transfer = new ShooterIntakeSubsystem(hardwareMap);
        BlockerSubsystem blocker = new BlockerSubsystem(hardwareMap);
        shooter.configureVelocityControl(DcMotor.ZeroPowerBehavior.FLOAT);
        ElapsedTime runtime = new ElapsedTime();
        boolean blockerOpen = false;

        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();
        runtime.reset();

        try {
            while (opModeIsActive()) {
                if (gamepad2.xWasPressed()) {
                    shooter.setVelocity(1100);
                } else if (gamepad2.aWasPressed()) {
                    shooter.setVelocity(0);
                }

                if (gamepad2.left_trigger > 0.1) {
                    blocker.close();
                    blockerOpen = false;
                } else if (gamepad2.leftBumperWasPressed()) {
                    blocker.open();
                    blockerOpen = true;
                }

                if (gamepad2.y) {
                    intake.runIn();
                } else if (gamepad2.b) {
                    intake.stop();
                }

                if (gamepad2.right_bumper) {
                    transfer.run();
                } else if (gamepad2.rightTriggerWasPressed()) {
                    transfer.stop();
                }

                DriveSubsystem.WheelPowers powers = drive.drive(
                        -gamepad1.left_stick_y,
                        gamepad1.left_stick_x,
                        gamepad1.right_stick_x
                );

                telemetry.addData("Shooter Velocity", shooter.velocity());
                telemetry.addData("Shooter Motor",
                        Math.abs(shooter.velocity()) > 50 ? "ON" : "OFF");
                telemetry.addData("Blocker", blockerOpen ? "open" : "closed");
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
            blocker.close();
        }
    }
}
