package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Constants2;

public final class PedroDriveSubsystem {
    private final Follower follower;
    private final DcMotor frontLeft;
    private final DcMotor frontRight;
    private final DcMotor backLeft;
    private final DcMotor backRight;

    private PedroDriveSubsystem(HardwareMap hardwareMap, Follower follower) {
        this.follower = follower;
        frontLeft = hardwareMap.get(DcMotor.class, "leftFront");
        frontRight = hardwareMap.get(DcMotor.class, "rightFront");
        backLeft = hardwareMap.get(DcMotor.class, "leftRear");
        backRight = hardwareMap.get(DcMotor.class, "rightRear");
        stopMotors();
    }

    public static PedroDriveSubsystem primary(HardwareMap hardwareMap) {
        return new PedroDriveSubsystem(hardwareMap, Constants.create(hardwareMap));
    }

    public static PedroDriveSubsystem secondary(HardwareMap hardwareMap) {
        Follower follower = new Follower(
                new PinpointLocalizer(hardwareMap, Constants2.PinpointConfig2),
                new Mecanum(hardwareMap, Constants2.mecanumConfig2),
                new Foresight(Constants2.ForesightConfig2)
        );
        return new PedroDriveSubsystem(hardwareMap, follower);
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

    public void stopMotors() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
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
