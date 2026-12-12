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
 * Pedro Pathing 3 configuration for the robot.
 *
 * Every value marked TODO must be replaced with the output of the AutoTune
 * procedures in {@link Tuning} before trusting autonomous paths.
 */
public class Constants {

    /**
     * Drive motors. Names and directions copied from configuration/Hardware.java
     * (frontLeft=em1, frontRight=cm2, backLeft=em0, backRight=cm3).
     * Verify them with the "Mecanum Tuner" procedure.
     */
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("em1");
        c.frontRightName.set("cm2");
        c.backLeftName.set("em0");
        c.backRightName.set("cm3");

        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

        c.manualBrakeMode.set(true);
    });

    /**
     * goBILDA Pinpoint. Must be named "pinpoint" in the robot configuration and
     * plugged into an I2C port other than port 0.
     * TODO: run "Pinpoint Tuner" and paste in the pod offsets and directions it gives you.
     */

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        c.xPodOffset.set(-7.572065028330026);
        c.yPodOffset.set(-6.414616101273117);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH); });

    /**
     * Path-following controller.
     * TODO: every number below is the Pedro docs' EXAMPLE robot, not ours.
     * Run "Foresight Tuner" and replace this whole block with what it generates.
     */

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.431494411096574);
                Controller secondaryTranslationalForward = Controller.proportional(0.15942565515717327);
                Controller primaryTranslationalLateral = Controller.proportional(0.804175915711183);
                Controller secondaryTranslationalLateral = Controller.proportional(0.29712151287906463);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013122423668182162));
                c.brake.set(Controller.proportionalFeedforward(0.011154060117954837));

                c.headingFeedback.set(Controller.proportional(2.7478824145607317));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06659312230328746, 0.004034393433149844));

                c.linearBrakeCoefficients.set(Matrix.diag(0.13873193477431667, 0.069113412806712));
                c.quadraticBrakeCoefficients.set(Matrix.diag(8.559353503244104E-4, 0.002109961829511971));

                c.maxAchievableForwardVelocity.set(74.15916958797033);
                c.maxAchievableStrafeVelocity.set(57.61406538736124);
                c.naturalForwardDeceleration.set(31.237368573191322);
                c.naturalStrafeDeceleration.set(67.95762435606571);
            }
    );

    public static Mecanum createDrivetrain(HardwareMap h) {
        return new Mecanum(h, drivetrainConfig);
    }

    public static PinpointLocalizer createLocalizer(HardwareMap h) {
        return new PinpointLocalizer(h, localizerConfig);
    }

    public static Foresight createAlgorithm() {
        return new Foresight(foresightConfig);
    }


    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
