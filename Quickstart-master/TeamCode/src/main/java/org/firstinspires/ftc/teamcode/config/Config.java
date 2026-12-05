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
            .MIN_POSITION(0.0)
            .MAX_POSITION(1.0)
            .DIRECTION(-1.0)
            .GEAR_RATIO(10.0 / 11.0)
            .SERVO_RANGE_DEG(350.0)
            .TURRET_CENTER(0.87)
            .MIN_AIM_DISTANCE(1.0)
            .TURRET_OFFSET_X(-1.5)
            .TURRET_OFFSET_Y(0.0);
    public static PIDFCoefficients flywheelPIDF = new PIDFCoefficients(145.0, 0.0, 0.0, 12.15);
}
