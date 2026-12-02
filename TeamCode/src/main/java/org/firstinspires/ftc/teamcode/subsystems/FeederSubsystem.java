package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

public final class FeederSubsystem {
    private final CRServo leftFeeder;
    private final CRServo rightFeeder;

    public FeederSubsystem(HardwareMap hardwareMap) {
        leftFeeder = hardwareMap.get(CRServo.class, "shooterServo");
        rightFeeder = hardwareMap.get(CRServo.class, "shooterServo2");
        stop();
    }

    public void setPower(double leftPower, double rightPower) {
        leftFeeder.setPower(leftPower);
        rightFeeder.setPower(rightPower);
    }

    public void stop() {
        setPower(0, 0);
    }
}
