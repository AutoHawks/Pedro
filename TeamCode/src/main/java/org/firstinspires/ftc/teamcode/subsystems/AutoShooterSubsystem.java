package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

public final class AutoShooterSubsystem {
    private final ShooterSubsystem shooter;
    private final ShooterIntakeSubsystem shooterIntake;

    public AutoShooterSubsystem(HardwareMap hardwareMap) {
        shooter = new ShooterSubsystem(hardwareMap);
        shooterIntake = new ShooterIntakeSubsystem(hardwareMap);
        shooter.configureVelocityControl();
        stop();
    }

    public void setVelocity(double velocity) {
        shooter.setVelocity(velocity);
    }

    public double velocity() {
        return shooter.velocity();
    }

    public void runShooterIntake() {
        shooterIntake.run();
    }

    /**
     * Stops both mechanisms independently. If stopping the flywheel throws,
     * the feed is still stopped, and the failure is logged.
     */
    public void stop() {
        try {
            shooter.stop();
        } catch (RuntimeException e) {
            System.out.println("[AutoShooterSubsystem] STOP FAILED shooter: " + e);
        }
        try {
            shooterIntake.stop();
        } catch (RuntimeException e) {
            System.out.println("[AutoShooterSubsystem] STOP FAILED shooterIntake: " + e);
        }
    }
}
