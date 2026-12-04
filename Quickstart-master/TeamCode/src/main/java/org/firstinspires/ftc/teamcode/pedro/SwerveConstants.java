package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.CoaxialPod;
import com.pedropathing.revhub.drivetrains.CoaxialPodConfig;
import com.pedropathing.revhub.drivetrains.Swerve;
import com.pedropathing.revhub.drivetrains.SwerveConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Configurable
public class SwerveConstants {
    public static CoaxialPodConfig leftFront = new CoaxialPodConfig(
            c -> {
                c.name.set("leftFront");
                c.motorName.set("lf");
                c.servoName.set("lfTurn");
                c.servoEncoderName.set("lfTurnEncoder");
                c.turnController.set(Controller.pid(0.45, 0, 0.0085)
                        .plus(Controller.proportionalFeedforward(0.015)));

                c.driveDirection.set(DcMotorSimple.Direction.REVERSE);
                c.servoDirection.set(DcMotorSimple.Direction.FORWARD);

                // Pedro 3.0.2 Swerve 座標：x = 前(+)/後(-)，y = 右(+)/左(-)
                c.podOffset.set(Vector2D.cartesian(4.5, -5.25));

                c.analogMinVoltage.set(0.003);
                c.analogMaxVoltage.set(3.196);

                c.angleOffsetRad.set(Math.toRadians(224.59));
            }
    );

    public static CoaxialPodConfig rightFront = new CoaxialPodConfig(
            c -> {
                c.name.set("rightFront");
                c.motorName.set("rf");
                c.servoName.set("rfTurn");
                c.servoEncoderName.set("rfTurnEncoder");
                c.turnController.set(Controller.pid(0.45, 0, 0.0085)
                        .plus(Controller.proportionalFeedforward(0.015)));

                c.driveDirection.set(DcMotorSimple.Direction.FORWARD);
                c.servoDirection.set(DcMotorSimple.Direction.FORWARD);

                c.podOffset.set(Vector2D.cartesian(4.5, 5.25));

                c.analogMinVoltage.set(0.0);
                c.analogMaxVoltage.set(3.191);

                c.angleOffsetRad.set(Math.toRadians(181.86));
            }
    );

    public static CoaxialPodConfig leftBack = new CoaxialPodConfig(
            c -> {
                c.name.set("leftBack");
                c.motorName.set("lb");
                c.servoName.set("lbTurn");
                c.servoEncoderName.set("lbTurnEncoder");
                c.turnController.set(Controller.pid(0.45, 0, 0.0085)
                        .plus(Controller.proportionalFeedforward(0.015)));

                c.driveDirection.set(DcMotorSimple.Direction.REVERSE);
                c.servoDirection.set(DcMotorSimple.Direction.FORWARD);

                c.podOffset.set(Vector2D.cartesian(-4.5, -5.25));

                c.analogMinVoltage.set(0.002);
                c.analogMaxVoltage.set(3.19);

                c.angleOffsetRad.set(Math.toRadians(215.91));
            }
    );

    public static CoaxialPodConfig rightBack = new CoaxialPodConfig(
            c -> {
                c.name.set("rightBack");
                c.motorName.set("rb");
                c.servoName.set("rbTurn");
                c.servoEncoderName.set("rbTurnEncoder");
                c.turnController.set(Controller.pid(0.45, 0, 0.0085)
                        .plus(Controller.proportionalFeedforward(0.015)));
                c.driveDirection.set(DcMotorSimple.Direction.FORWARD);
                c.servoDirection.set(DcMotorSimple.Direction.FORWARD);

                c.podOffset.set(Vector2D.cartesian(-4.5, 5.25));

                c.analogMinVoltage.set(0.002);
                c.analogMaxVoltage.set(3.192);

                c.angleOffsetRad.set(Math.toRadians(116.24));
            }
    );

    public static SwerveConfig driveConfig = new SwerveConfig(
            c -> {
                c.zeroPowerBehavior.set(SwerveConfig.ZeroPowerBehavior.IGNORE_ANGLE_CHANGES);
                c.manualBrakeMode.set(true);
                c.voltageCompensation.set(false);
            }
    );
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(1.262013593057948);
        c.yPodOffset.set(-1.7073940667580434);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.23541959370292453);
                Controller secondaryTranslationalForward = Controller.proportional(0.08698124934583257);
                Controller primaryTranslationalLateral = Controller.proportional(2.577304971529102);
                Controller secondaryTranslationalLateral = Controller.proportional(0.9522453201228248);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.016617830652098157));
                c.brake.set(Controller.proportionalFeedforward(0.014125156054283433));

                c.headingFeedback.set(Controller.proportional(3.2735042704636457));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03759104837170527, 0.024222314017444686));

                c.linearBrakeCoefficients.set(Matrix.diag(0.03648130466954876, 0.05665125883056756));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0030753578209755726, -4.67502187698038E-4));

                c.maxAchievableForwardVelocity.set(48.71563607611291);
                c.maxAchievableStrafeVelocity.set(43.583072941268746);
                c.naturalForwardDeceleration.set(70.09391222343754);
                c.naturalStrafeDeceleration.set(101.05547894517954);
            }
    );

    public static Swerve createSwerve(HardwareMap h) {
        CoaxialPod leftFrontPod = new CoaxialPod(h, leftFront);
        CoaxialPod rightFrontPod = new CoaxialPod(h, rightFront);
        CoaxialPod leftBackPod = new CoaxialPod(h, leftBack);
        CoaxialPod rightBackPod = new CoaxialPod(h, rightBack);
        return new Swerve(h, driveConfig, leftBackPod, leftFrontPod, rightBackPod, rightFrontPod);
    }

    public static Follower create(HardwareMap h) {
        return new Follower(new PinpointLocalizer(h, localizerConfig), createSwerve(h), new Foresight(foresightConfig));
    }
}