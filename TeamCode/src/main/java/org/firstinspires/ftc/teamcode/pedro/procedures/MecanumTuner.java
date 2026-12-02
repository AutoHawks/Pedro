package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.*;
import com.pedropathing.tuning.autotune.Display.FourWheelBot.Wheel;
import com.qualcomm.robotcore.hardware.DcMotor;

enum Direction {
    @DisplayName("Forward") FORWARD,
    @DisplayName("Reversed") REVERSE
}

public class MecanumTuner extends Procedure {
    public MecanumTuner() {
        super("Mecanum Tuner", "A procedure to find the directions of mecanum wheels.");
    }

    @Override
    public void run() throws InterruptedException {
        Inputs motorNames = inputs("Mecanum Motor Names", "Enter the names in HardwareMap of your drivetrain motors.");
        Inputs.Field<String> leftFrontName = motorNames.s("Front Left Name");
        Inputs.Field<String> rightFrontName = motorNames.s("Front Right Name");
        Inputs.Field<String> leftRearName = motorNames.s("Back Left Name");
        Inputs.Field<String> backRightName = motorNames.s("Back Right Name");
        awaitInputs(motorNames);

        confirmation("Motor Directions", "Each drivetrain motor will spin, one at a time. After each one, you will enter whether it spun forward or reversed. You may use the interactive diagram to see which wheel should be spinning and which direction is forward.");

        Direction leftFrontDirection = testMotor(Wheel.FRONT_LEFT, "Front Left", leftFrontName.get());
        Direction rightFrontDirection = testMotor(Wheel.FRONT_RIGHT, "Front Right", rightFrontName.get());
        Direction leftRearDirection = testMotor(Wheel.BACK_LEFT, "Back Left", leftRearName.get());
        Direction backRightDirection = testMotor(Wheel.BACK_RIGHT, "Back Right", backRightName.get());

        result("leftFrontName", leftFrontName.get());
        result("rightFrontName", rightFrontName.get());
        result("leftRearName", leftRearName.get());
        result("backRightName", backRightName.get());
        result("leftFrontDirection", leftFrontDirection);
        result("rightFrontDirection", rightFrontDirection);
        result("leftRearDirection", leftRearDirection);
        result("backRightDirection", backRightDirection);

        code(Language.JAVA, "public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {\n" +
                "    c.frontLeftName.set(\"" + leftFrontName.get() + "\");\n" +
                "    c.frontRightName.set(\"" + rightFrontName.get() + "\");\n" +
                "    c.backLeftName.set(\"" + leftRearName.get() + "\");\n" +
                "    c.backRightName.set(\"" + backRightName.get() + "\");\n" +
                "    c.frontLeftDirection.set(DcMotorSimple.Direction." + leftFrontDirection + ");\n" +
                "    c.frontRightDirection.set(DcMotorSimple.Direction." + rightFrontDirection + ");\n" +
                "    c.backLeftDirection.set(DcMotorSimple.Direction." + leftRearDirection + ");\n" +
                "    c.backRightDirection.set(DcMotorSimple.Direction." + backRightDirection + ");\n" +
                "});");
    }

    private Direction testMotor(Wheel wheel, String displayName, String hardwareName) throws InterruptedException {
        final boolean[] correctMotor = new boolean[1];
        final Direction[] direction = new Direction[1];

        withDisplay(Display.fourWheelBot(wheel, false), () -> {
            runOpMode(new SpinMotor(displayName, hardwareName));

            Inputs inputs = inputs(displayName, "Determine the " + displayName.toLowerCase() + " motor direction.");
            Inputs.Field<Boolean> correctMotorField = inputs.b("Did the " + displayName.toLowerCase() + " motor spin?").withDefault(true);
            Inputs.Field<Direction> directionField = inputs.e("Which way did the motor spin?", Direction.class);
            awaitInputs(inputs);

            correctMotor[0] = correctMotorField.get();
            direction[0] = directionField.get();
        });

        if (!correctMotor[0])
            abort("The wrong motor spun. Check that your motors are plugged into the correct ports, and that they are configured correctly. Then, try again.");

        return direction[0];
    }
}

class SpinMotor extends TuningOpMode<Void> {
    private final String name;

    public SpinMotor(String displayName, String hardwareName) {
        super(displayName, "The " + displayName.toLowerCase() + " motor will spin. The interactive diagram shows which way is forward. Click stop when you know if it is spinning forward or reversed.", true);
        this.name = hardwareName;
    }

    @SuppressWarnings("StatementWithEmptyBody")
    @Override
    protected Void runTuningOpMode() {
        DcMotor motor = hardwareMap.dcMotor.get(name);
        waitForStart();
        motor.setPower(0.5);
        while (opModeIsActive()) {
        }
        motor.setPower(0);
        return null;
    }
}