package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public final class BlockerSubsystem {
    private final Servo blocker;

    public BlockerSubsystem(HardwareMap hardwareMap) {
        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setDirection(Servo.Direction.REVERSE);
        close();
    }

    public void open() {
        blocker.setPosition(0.5);
    }

    public void close() {
        blocker.setPosition(0);
    }
}
