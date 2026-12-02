package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public final class ShooterSubsystem {
    private final DcMotorEx shooter;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
    }

    public void configureVelocityControl() {
        configureVelocityControl(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void configureVelocityControl(DcMotor.ZeroPowerBehavior zeroPowerBehavior) {
        shooter.setDirection(DcMotor.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(zeroPowerBehavior);
        shooter.setVelocityPIDFCoefficients(300, 0, 0, 10);
    }

    public void setVelocity(double velocity) {
        shooter.setVelocity(velocity);
    }

    public double velocity() {
        return shooter.getVelocity();
    }

    public void setPower(double power) {
        shooter.setPower(power);
    }

    public void stop() {
        shooter.setVelocity(0);
        shooter.setPower(0);
    }
}
