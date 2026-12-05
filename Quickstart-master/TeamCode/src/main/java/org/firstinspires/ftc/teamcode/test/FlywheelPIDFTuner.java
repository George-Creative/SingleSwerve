package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Config;

@Configurable
@TeleOp(name = "飛輪轉速PIDF調適", group = "tuner") // 搭配tool工具包
public class FlywheelPIDFTuner extends OpMode {
    public static double kp = 145.0;
    public static double ki = 0.0;
    public static double kd = 0.0;
    public static double kf = 12.5;
    public static double targetRPM = 0.0;

    private DcMotorEx flywheel;
    private TelemetryManager telemetryM;

    private double lastKp = Double.NaN;
    private double lastKi = Double.NaN;
    private double lastKd = Double.NaN;
    private double lastKf = Double.NaN;

    @Override
    public void init() {
        flywheel = hardwareMap.get(DcMotorEx.class, Config.flywheel.name);
        flywheel.setDirection(Config.flywheel.direction);
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setPower(0);

        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        applyPIDFIfChanged();
    }

    @Override
    public void loop() {
        applyPIDFIfChanged();

        if (targetRPM > 0) {
            flywheel.setVelocity(targetRPM / 60.0 * 28.0);
        } else {
            flywheel.setPower(0);
        }

        double currentRPM = flywheel.getVelocity() / 28.0 * 60.0;
        telemetryM.addData("targetRPM", targetRPM);
        telemetryM.addData("currentRPM", currentRPM);
        telemetryM.addData("errorRPM", targetRPM - currentRPM);
        telemetryM.update(telemetry);
    }

    @Override
    public void stop() {
        if (flywheel != null) {
            flywheel.setPower(0);
        }
    }

    private void applyPIDFIfChanged() {
        if (kp != lastKp || ki != lastKi || kd != lastKd || kf != lastKf) {
            flywheel.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(kp, ki, kd, kf)
            );
            lastKp = kp;
            lastKi = ki;
            lastKd = kd;
            lastKf = kf;
        }
    }
}
