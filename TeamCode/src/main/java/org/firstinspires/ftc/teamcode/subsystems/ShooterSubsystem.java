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

    /**
     * Stops the flywheel with a braking zero.
     *
     * <p>Every write is independent: if one fails, the others still run, and
     * the failure is logged. BRAKE is re-asserted so a zero command can never
     * leave the motor coasting, even when a caller explicitly configured
     * FLOAT earlier. Both zero velocity and zero power are written because
     * RUN_USING_ENCODER holds a velocity target: clearing only power would
     * leave that target in place.
     */
    public void stop() {
        try {
            shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } catch (RuntimeException e) {
            System.out.println("[ShooterSubsystem] STOP FAILED BRAKE: " + e);
        }
        try {
            shooter.setVelocity(0);
        } catch (RuntimeException e) {
            System.out.println("[ShooterSubsystem] STOP FAILED setVelocity(0): " + e);
        }
        try {
            shooter.setPower(0);
        } catch (RuntimeException e) {
            System.out.println("[ShooterSubsystem] STOP FAILED setPower(0): " + e);
        }
    }
}
