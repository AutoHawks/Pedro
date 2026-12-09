package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public final class IntakeSubsystem {
    private final DcMotor motor;
    private final CRServo leftRoller;
    private final CRServo rightRoller;

    public IntakeSubsystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, "intake");
        leftRoller = hardwareMap.get(CRServo.class, "intakeServoL");
        rightRoller = hardwareMap.get(CRServo.class, "intakeServoR");
        motor.setDirection(DcMotor.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        stop();
    }

    public void runIn() {
        motor.setPower(-1);
        leftRoller.setPower(1);
        rightRoller.setPower(-1);
    }

    /**
     * Stops all three intake devices. Each write is independent: a failure on
     * the motor can never skip the rollers, and every failure is logged. The
     * motor gets a braking zero; CR servos have no brake, so zero is their
     * only stop.
     */
    public void stop() {
        try {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } catch (RuntimeException e) {
            System.out.println("[IntakeSubsystem] STOP FAILED BRAKE: " + e);
        }
        try {
            motor.setPower(0);
        } catch (RuntimeException e) {
            System.out.println("[IntakeSubsystem] STOP FAILED motor.setPower(0): " + e);
        }
        try {
            leftRoller.setPower(0);
        } catch (RuntimeException e) {
            System.out.println("[IntakeSubsystem] STOP FAILED leftRoller.setPower(0): " + e);
        }
        try {
            rightRoller.setPower(0);
        } catch (RuntimeException e) {
            System.out.println("[IntakeSubsystem] STOP FAILED rightRoller.setPower(0): " + e);
        }
    }
}
