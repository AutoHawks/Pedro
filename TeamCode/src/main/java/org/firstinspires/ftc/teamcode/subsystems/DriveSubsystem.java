package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public final class DriveSubsystem {
    private final DcMotor leftFront;
    private final DcMotor rightFront;
    private final DcMotor leftRear;
    private final DcMotor rightRear;
    private final String unavailableReason;

    public DriveSubsystem(HardwareMap hardwareMap) {
        this(
                hardwareMap.get(DcMotor.class, "leftFront"),
                hardwareMap.get(DcMotor.class, "rightFront"),
                hardwareMap.get(DcMotor.class, "leftRear"),
                hardwareMap.get(DcMotor.class, "rightRear"),
                ""
        );
    }

    private DriveSubsystem(
            DcMotor leftFront,
            DcMotor rightFront,
            DcMotor leftRear,
            DcMotor rightRear,
            String unavailableReason
    ) {
        this.leftFront = leftFront;
        this.rightFront = rightFront;
        this.leftRear = leftRear;
        this.rightRear = rightRear;
        this.unavailableReason = unavailableReason;

        if (isReady()) {
            leftFront.setDirection(DcMotor.Direction.REVERSE);
            leftRear.setDirection(DcMotor.Direction.REVERSE);
            rightFront.setDirection(DcMotor.Direction.FORWARD);
            rightRear.setDirection(DcMotor.Direction.FORWARD);

            leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            stop();
        }
    }

    public static DriveSubsystem tryCreate(
            HardwareMap hardwareMap,
            String[] leftFrontNames,
            String[] leftRearNames,
            String[] rightFrontNames,
            String[] rightRearNames
    ) {
        DcMotor leftFront = findMotor(hardwareMap, leftFrontNames);
        DcMotor leftRear = findMotor(hardwareMap, leftRearNames);
        DcMotor rightFront = findMotor(hardwareMap, rightFrontNames);
        DcMotor rightRear = findMotor(hardwareMap, rightRearNames);

        StringBuilder missing = new StringBuilder();
        appendMissing(missing, "leftFront", leftFront);
        appendMissing(missing, "leftRear", leftRear);
        appendMissing(missing, "rightFront", rightFront);
        appendMissing(missing, "rightRear", rightRear);
        String reason = missing.length() == 0 ? "" : "missing " + missing;
        return new DriveSubsystem(leftFront, rightFront, leftRear, rightRear, reason);
    }

    public boolean isReady() {
        return leftFront != null && rightFront != null && leftRear != null && rightRear != null;
    }

    public String unavailableReason() {
        return unavailableReason;
    }

    public WheelPowers drive(double forward, double strafe, double turn) {
        double fl = forward + strafe + turn;
        double fr = forward - strafe - turn;
        double bl = forward - strafe + turn;
        double br = forward + strafe - turn;
        double scale = Math.max(1.0, Math.max(
                Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))
        ));

        WheelPowers powers = new WheelPowers(fl / scale, fr / scale, bl / scale, br / scale);
        setMotorPowers(powers);
        return powers;
    }

    private void setMotorPowers(WheelPowers powers) {
        if (!isReady()) {
            return;
        }
        leftFront.setPower(powers.frontLeft);
        rightFront.setPower(powers.frontRight);
        leftRear.setPower(powers.backLeft);
        rightRear.setPower(powers.backRight);
    }

    public void stop() {
        if (leftFront != null) {
            leftFront.setPower(0.0);
        }
        if (rightFront != null) {
            rightFront.setPower(0.0);
        }
        if (leftRear != null) {
            leftRear.setPower(0.0);
        }
        if (rightRear != null) {
            rightRear.setPower(0.0);
        }
    }

    private static DcMotor findMotor(HardwareMap hardwareMap, String[] names) {
        for (String name : names) {
            try {
                DcMotor motor = hardwareMap.tryGet(DcMotor.class, name);
                if (motor != null) {
                    return motor;
                }
            } catch (RuntimeException ignored) {
                // Optional drive discovery also tolerates names mapped to the wrong device type.
            }
        }
        return null;
    }

    private static void appendMissing(StringBuilder missing, String name, DcMotor motor) {
        if (motor == null) {
            if (missing.length() > 0) {
                missing.append(", ");
            }
            missing.append(name);
        }
    }

    public static final class WheelPowers {
        public final double frontLeft;
        public final double frontRight;
        public final double backLeft;
        public final double backRight;

        private WheelPowers(double frontLeft, double frontRight, double backLeft, double backRight) {
            this.frontLeft = frontLeft;
            this.frontRight = frontRight;
            this.backLeft = backLeft;
            this.backRight = backRight;
        }
    }
}
