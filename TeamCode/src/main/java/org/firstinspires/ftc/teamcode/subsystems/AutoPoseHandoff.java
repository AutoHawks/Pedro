package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;

public final class AutoPoseHandoff {
    private static volatile Pose latestPose;

    private AutoPoseHandoff() {
    }

    public static void publish(Pose pose) {
        latestPose = pose;
    }

    public static Pose latest() {
        return latestPose;
    }

    public static Pose consume() {
        Pose pose = latestPose;
        latestPose = null;
        return pose;
    }

    public static void clear() {
        latestPose = null;
    }
}
