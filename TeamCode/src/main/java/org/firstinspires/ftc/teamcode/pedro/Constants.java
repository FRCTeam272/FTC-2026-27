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
        c.frontLeftName.set("frontLeft");
        c.frontRightName.set("frontRight");
        c.backLeftName.set("backLeft");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    // with PP automatic offsets 12/11/2026
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        c.xPodOffset.set(2.1065551701224066);
        c.yPodOffset.set(-5.167781405400081);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.27451750347813214);
                Controller secondaryTranslationalForward = Controller.proportional(0.10142688229238178);
                Controller primaryTranslationalLateral = Controller.proportional(0.4100161700665311);
                Controller secondaryTranslationalLateral = Controller.proportional(0.15149001900574258);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012926747082660072));
                c.brake.set(Controller.proportionalFeedforward(0.01098773502026106));

                c.headingFeedback.set(Controller.proportional(2.9528636257856937));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.038800921819670646, 0.008959213613042428));

                c.linearBrakeCoefficients.set(Matrix.diag(0.1077850223739685, 0.08578008955654344));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0017510353448751933, 0.001825186886611056));

                c.maxAchievableForwardVelocity.set(61.18406519926867);
                c.maxAchievableStrafeVelocity.set(46.6559531212542);
                c.naturalForwardDeceleration.set(50.51108681307875);
                c.naturalStrafeDeceleration.set(84.94758132084131);
            }
    );

//    public static ForesightConfig foresightConfig = new ForesightConfig(
//            c -> {
//                Controller primaryTranslationalForward = Controller.proportional(0.2686400433272684);
//                Controller secondaryTranslationalForward = Controller.proportional(0.09925531781526528);
//                Controller primaryTranslationalLateral = Controller.proportional(0.4794340216358856);
//                Controller secondaryTranslationalLateral = Controller.proportional(0.17713806028146334);
//
//                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
//                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));
//
//                c.coast.set(Controller.proportionalFeedforward(0.012524346278723996));
//                c.brake.set(Controller.proportionalFeedforward(0.010645694336915396));
//
//                c.headingFeedback.set(Controller.proportional(2.9169974720165848));
//                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.024620209083917613, 0.010489106165573673));
//
//                c.linearBrakeCoefficients.set(Matrix.diag(0.07991414585635662, 0.05207971791731988));
//                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002201648614694768, 0.0024966841240014743));
//
//                c.maxAchievableForwardVelocity.set(76.41327975746637);
//                c.maxAchievableStrafeVelocity.set(63.19591355269881);
//                c.naturalForwardDeceleration.set(55.243374429351924);
//                c.naturalStrafeDeceleration.set(80.08059123962235);
//            }
//

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig));
        //return null;
    }
}