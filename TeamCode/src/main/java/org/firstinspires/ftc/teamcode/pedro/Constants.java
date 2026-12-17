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

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("front_left");
        c.frontRightName.set("front_right");
        c.backLeftName.set("back_left");
        c.backRightName.set("back_right");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odo");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(1.1373483853077326);
        c.yPodOffset.set(-4.001382242037556);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    static double poop = 10.0;
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.27350759365756264 / poop); //0.37350759365756264
                Controller secondaryTranslationalForward = Controller.proportional(0.1380010755497569 / poop);
                Controller primaryTranslationalLateral = Controller.proportional(0.3842997139117145 / poop); //0.5842997139117145
                Controller secondaryTranslationalLateral = Controller.proportional(0.21588313151447822 / poop);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.00993940262204624 / poop ));
                c.brake.set(Controller.proportionalFeedforward(0.008448492228739304 / poop));

                c.headingFeedback.set(Controller.proportional(9.852250161852757 / poop));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06845373650469887, 0.0058111526427983996));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10897528465284838, 0.030935048225515203));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013651457155722188, 0.0024998138946439965));

                c.maxAchievableForwardVelocity.set(84.92594437803876);
                c.maxAchievableStrafeVelocity.set(68.93483607461656);
                c.naturalForwardDeceleration.set(26.765073580721854);
                c.naturalStrafeDeceleration.set(55.39301911511417);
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