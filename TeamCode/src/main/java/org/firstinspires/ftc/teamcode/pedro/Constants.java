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

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("BLM");
        c.frontRightName.set("BRM");
        c.backLeftName.set("FLM");
        c.backRightName.set("FRM");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odo");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-5.790866);
        c.yPodOffset.set(1.531496);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {

                Controller primaryTranslationalForward = Controller.proportional(0.4643590751183908);
                Controller secondaryTranslationalForward = Controller.proportional(0.1715682703532386);
                Controller primaryTranslationalLateral = Controller.proportional(0.9418612062343398);
                Controller secondaryTranslationalLateral = Controller.proportional(0.34799254870865076);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.0132834414080486));
                c.brake.set(Controller.proportionalFeedforward(0.01129092519684131));

                c.headingFeedback.set(Controller.proportional(2.9614410327586786));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06963164979852896, 0.004937267132175425));

                c.linearBrakeCoefficients.set(Matrix.diag(0.12688690226955282, 0.10632437290891254));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018648029306974118, 0.0011045184346746703));

                c.maxAchievableForwardVelocity.set(73.02871363952306);
                c.maxAchievableStrafeVelocity.set(54.4109627161978);
                c.naturalForwardDeceleration.set(30.13298070724244);
                c.naturalStrafeDeceleration.set(69.78782478124191);

            }
    );
}