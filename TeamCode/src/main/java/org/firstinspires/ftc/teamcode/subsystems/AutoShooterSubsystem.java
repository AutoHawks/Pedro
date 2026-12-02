package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

public final class AutoShooterSubsystem {
    private final ShooterSubsystem shooter;
    private final FeederSubsystem feeder;
    private final TransferSubsystem transfer;

    public AutoShooterSubsystem(HardwareMap hardwareMap) {
        shooter = new ShooterSubsystem(hardwareMap);
        feeder = new FeederSubsystem(hardwareMap);
        transfer = new TransferSubsystem(hardwareMap);
        shooter.configureVelocityControl();
        stop();
    }

    public void setVelocity(double velocity) {
        shooter.setVelocity(velocity);
    }

    public double velocity() {
        return shooter.velocity();
    }

    public void startFeeding(double transferPower) {
        feeder.setPower(-1, 1);
        transfer.setPower(transferPower);
    }

    public void stop() {
        shooter.stop();
        feeder.stop();
        transfer.stop();
    }
}
