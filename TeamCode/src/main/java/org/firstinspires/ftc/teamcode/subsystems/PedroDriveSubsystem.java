package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Constants2;

public final class PedroDriveSubsystem {
    private final Follower follower;

    private PedroDriveSubsystem(Follower follower) {
        this.follower = follower;
    }

    public static PedroDriveSubsystem primary(HardwareMap hardwareMap) {
        return new PedroDriveSubsystem(Constants.create(hardwareMap));
    }

    public static PedroDriveSubsystem secondary(HardwareMap hardwareMap) {
        Follower follower = new Follower(
                new PinpointLocalizer(hardwareMap, Constants2.PinpointConfig2),
                new Mecanum(hardwareMap, Constants2.mecanumConfig2),
                new Foresight(Constants2.ForesightConfig2)
        );
        return new PedroDriveSubsystem(follower);
    }

    public Follower follower() {
        return follower;
    }

    public void setPose(Pose pose) {
        follower.setPose(pose);
    }

    public Pose pose() {
        return follower.pose();
    }

    public void update() {
        follower.update();
    }

    public boolean isBusy() {
        return follower.isBusy();
    }

    public boolean hasCurrentPath() {
        return follower.currentPath() != null;
    }

    public double distanceToEndpoint() {
        return follower.distanceToEndpoint();
    }

    public int pathIndex() {
        return follower.pathIndex();
    }
}
