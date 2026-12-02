package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Drive Train Test", group = "Test")
public class driveTrainTest extends LinearOpMode {
    private static final double MOTION_SAMPLE_SECONDS = 0.2;
    private static final double MOTION_DEADZONE_INCHES_PER_SECOND = 0.5;

    @Override
    public void runOpMode() {
        Drivetrain drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);
        Localizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        localizer.setPose(Pose.zero());

        telemetry.addLine("Left stick: move | Right stick X: turn");
        telemetry.addLine("Measured movement uses Pinpoint odometry.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        localizer.setPose(Pose.zero());
        localizer.update();
        Pose samplePose = localizer.pose();
        ElapsedTime sampleTimer = new ElapsedTime();
        double forwardVelocity = 0;
        double strafeVelocity = 0;

        while (opModeIsActive()) {
            double forwardInput = -gamepad1.left_stick_y;
            double strafeInput = -gamepad1.left_stick_x;
            double turnInput = -gamepad1.right_stick_x;

            drivetrain.drive(new DrivePowers(forwardInput, strafeInput, turnInput), true);
            localizer.update();

            if (sampleTimer.seconds() >= MOTION_SAMPLE_SECONDS) {
                Pose currentPose = localizer.pose();
                double elapsedSeconds = sampleTimer.seconds();
                double deltaX = currentPose.x() - samplePose.x();
                double deltaY = currentPose.y() - samplePose.y();
                double heading = currentPose.heading();

                forwardVelocity = (deltaX * Math.cos(heading) + deltaY * Math.sin(heading))
                        / elapsedSeconds;
                strafeVelocity = (-deltaX * Math.sin(heading) + deltaY * Math.cos(heading))
                        / elapsedSeconds;

                samplePose = currentPose;
                sampleTimer.reset();
            }

            telemetry.addData("Controller input", "forward %.2f, strafe %.2f, turn %.2f",
                    forwardInput, strafeInput, turnInput);
            telemetry.addData("Measured direction", motionDirection(forwardVelocity, strafeVelocity));
            telemetry.addData("Measured forward", "%.2f in/s", forwardVelocity);
            telemetry.addData("Measured strafe", "%.2f in/s", strafeVelocity);
            telemetry.addData("Position (X, Y)", "%.1f, %.1f in",
                    localizer.pose().x(), localizer.pose().y());
            telemetry.update();
        }
    }

    private String motionDirection(double forwardVelocity, double strafeVelocity) {
        boolean movingForward = forwardVelocity > MOTION_DEADZONE_INCHES_PER_SECOND;
        boolean movingBackward = forwardVelocity < -MOTION_DEADZONE_INCHES_PER_SECOND;
        boolean movingLeft = strafeVelocity > MOTION_DEADZONE_INCHES_PER_SECOND;
        boolean movingRight = strafeVelocity < -MOTION_DEADZONE_INCHES_PER_SECOND;

        if (!movingForward && !movingBackward && !movingLeft && !movingRight) {
            return "Stationary / below odometry threshold";
        }

        String longitudinal = movingForward ? "Forward" : movingBackward ? "Backward" : "";
        String lateral = movingLeft ? "Left" : movingRight ? "Right" : "";
        if (longitudinal.isEmpty()) {
            return lateral;
        }
        if (lateral.isEmpty()) {
            return longitudinal;
        }
        return longitudinal + "-" + lateral;
    }
}
