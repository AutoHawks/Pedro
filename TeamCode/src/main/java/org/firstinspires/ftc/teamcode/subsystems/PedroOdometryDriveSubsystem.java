package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.robotcore.hardware.HardwareMap;

public final class PedroOdometryDriveSubsystem {
    private final Drivetrain drivetrain;
    private final PinpointOdometrySubsystem odometry;

    public PedroOdometryDriveSubsystem(
            HardwareMap hardwareMap,
            MecanumConfig drivetrainConfig,
            PinpointConfig localizerConfig
    ) {
        drivetrain = new Mecanum(hardwareMap, drivetrainConfig);
        odometry = new PinpointOdometrySubsystem(hardwareMap, localizerConfig);
    }

    public void setPose(Pose pose) {
        odometry.setPose(pose);
    }

    public Pose pose() {
        return odometry.pose();
    }

    public void drive(double forward, double strafe, double turn) {
        drivetrain.drive(new DrivePowers(forward, strafe, turn), true);
    }

    public void update() {
        odometry.update();
    }

    public void stop() {
        drivetrain.drive(new DrivePowers(0, 0, 0), true);
    }
}
