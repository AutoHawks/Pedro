package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;

public final class PinpointOdometrySubsystem {
    private final Localizer localizer;

    public PinpointOdometrySubsystem(HardwareMap hardwareMap, PinpointConfig config) {
        localizer = new PinpointLocalizer(hardwareMap, config);
    }

    public void setPose(Pose pose) {
        localizer.setPose(pose);
    }

    public Pose pose() {
        return localizer.pose();
    }

    public void update() {
        localizer.update();
    }
}
