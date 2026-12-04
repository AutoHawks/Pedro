package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public final class ShooterIntakeSubsystem {
    private static final double RUN_POWER = 0.5;

    private final DcMotor motor;

    public ShooterIntakeSubsystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "shooterIntake");
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        stop();
    }

    public void run() {
        motor.setPower(RUN_POWER);
    }

    public void stop() {
        motor.setPower(0);
    }
}
