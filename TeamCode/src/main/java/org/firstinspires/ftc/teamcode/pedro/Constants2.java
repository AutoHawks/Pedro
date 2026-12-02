package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants2 {

    public static MecanumConfig mecanumConfig2 = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftRear");
        c.backRightName.set("rightRear");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });
    public static PinpointConfig PinpointConfig2 = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.5459287147822347);
        c.yPodOffset.set(-3.4026682095264826);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig ForesightConfig2 = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.1762461894471652);
                Controller secondaryTranslationalForward = Controller.proportional(0.06511825761581153);
                Controller primaryTranslationalLateral = Controller.proportional(0.21713135832948421);
                Controller secondaryTranslationalLateral = Controller.proportional(0.08022423504599552);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012282288305911998));
                c.brake.set(Controller.proportionalFeedforward(0.010439945060025197));

                c.headingFeedback.set(Controller.proportional(3.5794963315363066));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04516096161654312, 0.006195740816490101));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06604705632939473, 0.03458257840913083));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001386067682161508, 0.0020182036883411615));

                c.maxAchievableForwardVelocity.set(84.25649038723103);
                c.maxAchievableStrafeVelocity.set(74.30898667738818);
                c.naturalForwardDeceleration.set(36.690975319189725);
                c.naturalStrafeDeceleration.set(103.63555861242128);
            }
    );
}