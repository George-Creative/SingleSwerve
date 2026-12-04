package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

public class Tuning {
    // Tuners go here
    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }
    // ==============================================
    // mecanum tuning
    // ==============================================

//    @Tuner
//    public static Procedure mecanumTuner() {
//        return new MecanumTuner();
//    }
//
//    @Tuner
//    public static Procedure MecanumTest() {
//        return new Tests(
//                // Drivetrain
//                hardwareMap -> new Mecanum(
//                        hardwareMap,
//                        MecanumConstants.drivetrainConfig
//                ),
//
//                // Localizer
//                hardwareMap -> new PinpointLocalizer(
//                        hardwareMap,
//                        MecanumConstants.localizerConfig
//                ),
//
//                // Algorithm
//                () -> new Foresight(
//                        MecanumConstants.foresightConfig
//                )
//        );
//    }
//    @Tuner
//    public static Procedure MecanumForesightTuner() {
//        return new ForesightTuner((hardwareMap) -> new PinpointLocalizer(hardwareMap, MecanumConstants.localizerConfig), (hardwareMap) -> new Mecanum(hardwareMap, MecanumConstants.drivetrainConfig));
//    }

    // ==============================================
    // swerve tuning
    // ==============================================
    @Tuner
    public static Procedure SwerveTest() {
        return new Tests(
                // Drivetrain（必須傳入 4 顆 CoaxialPod，否則 Swerve 沒有輪子）
                SwerveConstants::createSwerve,

                // Localizer
                hardwareMap -> new PinpointLocalizer(
                        hardwareMap,
                        SwerveConstants.localizerConfig
                ),

                // Algorithm
                () -> new Foresight(
                        SwerveConstants.foresightConfig
                )
        );
    }
    @Tuner
    public static Procedure SwerveForesightTuner() {
        return new ForesightTuner(
                hardwareMap -> new PinpointLocalizer(hardwareMap, SwerveConstants.localizerConfig),
                SwerveConstants::createSwerve
        );
    }
}
