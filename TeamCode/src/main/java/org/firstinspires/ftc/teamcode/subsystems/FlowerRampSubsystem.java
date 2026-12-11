package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public final class FlowerRampSubsystem {
    private static final double START_POSITION = 20 / 180.0;
    private static final double DOWN_POSITION = 105 / 180.0;

    private final Servo rampServoL;
    private final Servo rampServoR;
    private boolean down;

    public FlowerRampSubsystem(HardwareMap hardwareMap) {
        rampServoL = hardwareMap.get(Servo.class, "rampServoL");
        rampServoR = hardwareMap.get(Servo.class, "rampServoR");
        rampServoR.setDirection(Servo.Direction.REVERSE);
        up();
    }

    public void down() {
        rampServoL.setPosition(DOWN_POSITION);
        rampServoR.setPosition(DOWN_POSITION);
        down = true;
    }

    public void up() {
        rampServoL.setPosition(START_POSITION);
        rampServoR.setPosition(START_POSITION);
        down = false;
    }

    public boolean isDown() {
        return down;
    }

    public double leftAngleDegrees() {
        return rampServoL.getPosition() * 180.0;
    }

    public double rightAngleDegrees() {
        return rampServoR.getPosition() * 180.0;
    }
}
