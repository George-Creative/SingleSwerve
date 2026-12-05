package org.firstinspires.ftc.teamcode.config;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.controllers.Controller;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.config.util.MotorConfig;
import org.firstinspires.ftc.teamcode.config.util.ServoConfig;
import org.firstinspires.ftc.teamcode.config.util.TurretConfig;

@Configurable
public class Config {
    // =============================================
    // drive
    // =============================================
    public enum DriveMode{
        Mecanum, Swerve
    }
    public static DriveMode driveMode = DriveMode.Swerve;

    public static Controller teleopHeadingPID = Controller.pid(0.4, 0.0, 0.005);
    // =============================================
    // 測試參數
    // =============================================
    public static double targetRPM = 0;

    // =============================================
    // 子系統是否開啟?
    // =============================================
    public static boolean isDrivetrainEnable = true;
    public static boolean isFlywheelEnable   = true;
    public static boolean isIntakeEnable     = true;
    public static boolean isTurretEnable     = true;

    // =============================================
    // 硬體設定
    // =============================================
    public static MotorConfig intake1 = new MotorConfig("intake 1", DcMotorSimple.Direction.FORWARD);
    public static MotorConfig intake2 = new MotorConfig("intake 2", DcMotorSimple.Direction.FORWARD);
    public static MotorConfig flywheel = new MotorConfig("shooter", DcMotorSimple.Direction.REVERSE);
    public static ServoConfig turret = new ServoConfig("turn");

    // =============================================
    // 機器參數
    // =============================================
    public static TurretConfig turretConfig = new TurretConfig()
            .ENCODER_NAME("turnEncoder")
            .SERVO_DIRECTION(DcMotorSimple.Direction.FORWARD)
            .DIRECTION(-1.0)
            .GEAR_RATIO(10.0 / 11.0)
            .ANALOG_MIN_VOLTAGE(0.0)
            .ANALOG_MAX_VOLTAGE(3.2)
            .ZERO_SERVO_DEG(0.0)
            .MIN_ANGLE_DEG(-270.0)
            .MAX_ANGLE_DEG(270.0)
            .KP(0.012)
            .KI(0.0)
            .KD(0.0003)
            .KS(0.04)
            .ANGLE_TOLERANCE_DEG(1.5)
            .MAX_POWER(0.8)
            .MIN_AIM_DISTANCE(1.0)
            .TURRET_OFFSET_X(-1.5)
            .TURRET_OFFSET_Y(0.0);
    public static PIDFCoefficients flywheelPIDF = new PIDFCoefficients(145.0, 0.0, 0.0, 12.15);
}
