package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Настройки Pedro Pathing для этого робота: имена и направления моторов меканума
 * и параметры одометрии Pinpoint (смещения подов в дюймах).
 */
public class Constants {
    /**
     * Моторы шасси: имена в конфиге Driver Station и направления (правая сторона развёрнута).
     */
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("lf");
        c.frontRightName.set("rf");
        c.backLeftName.set("lb");
        c.backRightName.set("rb");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pc");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        c.xPodOffset.set(2.5136866531972815);
        c.yPodOffset.set(1.210147977813961);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3687758971341595);
                Controller secondaryTranslationalForward = Controller.proportional(0.13625284011761912);
                Controller primaryTranslationalLateral = Controller.proportional(1.94707899751642);
                Controller secondaryTranslationalLateral = Controller.proportional(0.7193936626733103);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.018653104414812858));
                c.brake.set(Controller.proportionalFeedforward(0.01585513875259093));

                c.headingFeedback.set(Controller.proportional(4.511465358654889));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04789017395540674, 0.005452107889989605));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09632894186058809, 0.05103656131514045));
                c.quadraticBrakeCoefficients.set(Matrix.diag(9.961119800169025E-4, 0.0016960589831685458));

                c.maxAchievableForwardVelocity.set(60.29848898853061);
                c.maxAchievableStrafeVelocity.set(45.64064626080585);
                c.naturalForwardDeceleration.set(50.10661284371732);
                c.naturalStrafeDeceleration.set(68.60987417537625);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
    

}