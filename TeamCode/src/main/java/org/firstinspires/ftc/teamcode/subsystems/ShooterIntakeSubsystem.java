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

    /**
     * Stops the feed motor with a braking zero. The BRAKE re-assert and the
     * zero write are independent, so a failure on one still attempts the
     * other, and the failure is logged rather than hidden.
     */
    public void stop() {
        try {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } catch (RuntimeException e) {
            System.out.println("[ShooterIntakeSubsystem] STOP FAILED BRAKE: " + e);
        }
        try {
            motor.setPower(0);
        } catch (RuntimeException e) {
            System.out.println("[ShooterIntakeSubsystem] STOP FAILED setPower(0): " + e);
        }
    }
}
