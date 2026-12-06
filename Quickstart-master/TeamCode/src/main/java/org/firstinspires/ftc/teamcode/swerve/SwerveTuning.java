package org.firstinspires.ftc.teamcode.swerve;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.pedro.SwerveConstants.ModuleConstants;

@Configurable
public final class SwerveTuning {
    private SwerveTuning() {
    }

    // 這個 class 會出現在 Panels 的 Configurable 頁面。
    // 調 PID 時改這裡的數值，程式每個 loop 會讀最新值，不需要重新部署；調好後請同步寫回 SwerveConstants。

    // ===== Turning PID（轉向角度閉迴路即時調參） =====

    /** 轉向比例增益 P（單位：power / rad）。提高可加快對準速度，過高會震盪。 */
    public static double turnP = ModuleConstants.kTurnP;
    /** 轉向積分增益 I（單位：power / (rad·s)）。用於消除穩態誤差，初期建議維持 0。 */
    public static double turnI = ModuleConstants.kTurnI;
    /** 轉向微分增益 D（單位：power / (rad/s)）。用於抑制過衝，待 P 穩定後再微調。 */
    public static double turnD = ModuleConstants.kTurnD;

    /** 一般行駛時轉向 CRServo 的最大輸出功率上限（0.0 ~ 1.0）。 */
    public static double turnMaxOutput = ModuleConstants.kTurnMaxOutput;
    /** Init 初始化對齊輪角時的最大輸出功率上限（0.0 ~ 1.0），建議比 turnMaxOutput 保守。 */
    public static double turnInitMaxOutput = ModuleConstants.kTurnInitMaxOutput;

    /** 轉向靜摩擦前饋 kS（0.0 ~ 1.0）。誤差大於死區時疊加，讓小誤差也能推動 CRServo（通常 0.02~0.08）。 */
    public static double turnStaticOutput = ModuleConstants.kTurnStaticOutput;
    /** 轉向誤差死區（度）。角度誤差小於此值時輸出 0 並重置積分，減少抖動。 */
    public static double turnDeadbandDeg = Math.toDegrees(ModuleConstants.kTurnDeadbandRad);
    /** 轉向 PID 積分項下限（防積分飽和 anti-windup）。 */
    public static double turnIntegralMin = ModuleConstants.kTurnIntegralMin;
    /** 轉向 PID 積分項上限（防積分飽和 anti-windup）。 */
    public static double turnIntegralMax = ModuleConstants.kTurnIntegralMax;

    // ===== Drive PID 與速度補償 =====

    /** 是否啟用驅動輪速度閉迴路 PID（false = 純開迴路 power 輸出）。 */
    public static boolean enableDrivePID = ModuleConstants.kEnableDrivePID;
    /** 是否啟用餘弦速度補償（驅動速度乘上 cos(轉向誤差)，減少輪子尚未到位時的拖曳）。 */
    public static boolean enableCosineCompensation = ModuleConstants.kEnableCosineCompensation;
    /** 驅動速度 PID 比例增益 P（僅在 enableDrivePID = true 時生效）。 */
    public static double driveP = ModuleConstants.kDriveP;
    /** 驅動速度 PID 積分增益 I（僅在 enableDrivePID = true 時生效）。 */
    public static double driveI = ModuleConstants.kDriveI;
    /** 驅動速度 PID 微分增益 D（僅在 enableDrivePID = true 時生效）。 */
    public static double driveD = ModuleConstants.kDriveD;

    // ===== TeleOp 速度倍率 =====

    /** 每次調整平移速度倍率時的增減步進值（0.0 ~ 1.0）。 */
    public static double teleopTranslationMultiplierStep = 0.05;
    /** 每次調整旋轉速度倍率時的增減步進值（0.0 ~ 1.0）。 */
    public static double teleopRotationMultiplierStep = 0.05;
    /** 速度倍率允許調降的最低下限（0.0 ~ 1.0）。 */
    public static double teleopMinMultiplier = 0.10;
    /** TeleOp 啟動時的初始平移速度倍率（1.0 = 全速）。 */
    public static double teleopInitialTranslationMultiplier = 1.00;
    /** TeleOp 啟動時的初始旋轉速度倍率（1.0 = 全速）。 */
    public static double teleopInitialRotationMultiplier = 1.00;

    // ===== Heading Hold（航向鎖定） =====

    /** 是否啟用平移時的航向鎖定功能（避免直走時車頭緩慢偏斜）。 */
    public static boolean enableHeadingHold = true;
    /** 航向鎖定比例增益 P（單位：(rad/s) / rad）。過低會偏斜，過高會左右擺動。 */
    public static double headingHoldP = 4.0;
    /** 航向鎖定允許輸出的最大旋轉修正角速度（rad/s）。 */
    public static double headingHoldMaxRadPerSec = 3.0;
    /** 航向鎖定誤差死區（度）。角度偏差小於此值時不修正。 */
    public static double headingHoldDeadbandDeg = 0.5;
}
