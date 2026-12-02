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

    public void stop() {
        motor.setPower(0);
        leftRoller.setPower(0);
        rightRoller.setPower(0);
    }
}
