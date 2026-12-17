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
        c.frontLeftName.set("fL");
        c.frontRightName.set("fR");
        c.backLeftName.set("bL");
        c.backRightName.set("bR");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);

        c.manualBrakeMode.set(true);

    });


    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("Pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(0.1859736067103589);
        c.yPodOffset.set(3.405213243379368);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.35);
                Controller secondaryTranslationalForward = Controller.proportional(0.141223522361663);
                Controller primaryTranslationalLateral = Controller.proportional(0.5928390096151626);
                Controller secondaryTranslationalLateral = Controller.proportional(0.21903817310271867);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013032583735004663));
                c.brake.set(Controller.proportionalFeedforward(0.011077696174753963));


//           old heading p     6.901837025261235
                c.headingFeedback.set(Controller.proportional(6.901837025261235));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06589842729681789, 0.003876056943318292));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07454387390598623, 0.07134883408336903));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002059106273833219, 0.001603516341124202));

                c.maxAchievableForwardVelocity.set(68.6158512486023);
                c.maxAchievableStrafeVelocity.set(53.84242961742719);
                c.naturalForwardDeceleration.set(31.85848128860576);
                c.naturalStrafeDeceleration.set(243.78526398393052);
            }
    );

    public static Follower create(HardwareMap h) {
        // return new Follower(Drivetrain, Localizer, Foresight);

        return new Follower (
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h,drivetrainConfig),
                new Foresight(foresightConfig)
        );

    }
//    0.3822293253513896



}