package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.swerveBridge.Swerve;

@Configurable
public class SwerveConstants {

    public static final class ModuleConstants {
        private ModuleConstants() {
        }

        // ===== Drive encoder 換算 =====

        /** 驅動輪直徑（公尺）。用於將馬達編碼器 ticks 換算為線速度與行進距離。 */
        public static final double kWheelDiameterMeters = 0.050;
        /** 驅動齒輪比（馬達轉 1 圈時，輪子轉幾圈）。例如 1.0 / 7.5 代表 7.5:1 減速。 */
        public static final double kDriveGearRatio = 1.0 / 7.5;
        /** 驅動馬達原始編碼器每轉 ticks 數（CPR，例如 28 ticks/rev 裸馬達）。 */
        public static final double kDriveEncoderTicksPerMotorRev = 28.0;
        /** 換算係數：每 1 tick 對應輪子前進的公尺數（自動由輪徑、齒輪比與 CPR 計算）。 */
        public static final double kDriveTicksToMeters =
                (Math.PI * kWheelDiameterMeters * kDriveGearRatio) / kDriveEncoderTicksPerMotorRev;

        // ===== 類比絕對編碼器與轉向機構 =====

        /** 類比絕對編碼器理論最大供電／輸出電壓上限（伏特，REV Hub 類比埠為 3.3V）。 */
        public static final double kAnalogEncoderRangeVolts = 3.3;
        /** 轉向機構齒輪比（編碼器轉幾圈 = 舵輪轉 1 圈；GearRatio_1 同軸設計為 1.0）。 */
        public static final double kServoTurnsPerWheelTurn = 1.0;

        // ===== Turning PID（轉向角度閉迴路控制） =====

        /** 轉向比例增益 P（單位：power / rad）。數值越大對準越快，過大會震盪。 */
        public static final double kTurnP = 0.15;
        /** 轉向積分增益 I（單位：power / (rad·s)）。用於消除穩態誤差，初期建議維持 0。 */
        public static final double kTurnI = 0.00;
        /** 轉向微分增益 D（單位：power / (rad/s)）。用於抑制過衝與震盪，待 P 穩定後再微調。 */
        public static final double kTurnD = 0.00;

        /** 一般行駛時轉向 CRServo 的最大輸出功率上限（0.0 ~ 1.0）。 */
        public static final double kTurnMaxOutput = 0.60;
        /** Init 初始化對齊輪角時的安全最大輸出功率（0.0 ~ 1.0），避免開機大幅甩動。 */
        public static final double kTurnInitMaxOutput = 0.25;
        /** 轉向允許誤差死區（弧度）。誤差小於此值時停止轉向輸出並重置積分，避免抖動。 */
        public static final double kTurnDeadbandRad = Math.toRadians(1.0);
        /** 轉向靜摩擦前饋 kS（0.0 ~ 1.0）。誤差在死區外時額外疊加，克服 CRServo 死區與靜摩擦。 */
        public static final double kTurnStaticOutput = 0.04;
        /** 轉向 PID 積分項下限（防積分飽和 anti-windup）。 */
        public static final double kTurnIntegralMin = -0.25;
        /** 轉向 PID 積分項上限（防積分飽和 anti-windup）。 */
        public static final double kTurnIntegralMax = 0.25;

        // ===== Drive PID 與速度補償 =====

        /** 是否啟用驅動輪速度閉迴路 PID（false = 純開迴路 power 映射，建議先驗證開迴路再開啟）。 */
        public static final boolean kEnableDrivePID = false;
        /** 是否啟用餘弦速度補償（驅動速度乘上 cos(轉向誤差)，減少輪子尚未對正時的拖曳）。 */
        public static final boolean kEnableCosineCompensation = true;
        /** 驅動速度 PID 比例增益 P（僅在 kEnableDrivePID = true 時生效）。 */
        public static final double kDriveP = 0.0;
        /** 驅動速度 PID 積分增益 I（僅在 kEnableDrivePID = true 時生效）。 */
        public static final double kDriveI = 0.0;
        /** 驅動速度 PID 微分增益 D（僅在 kEnableDrivePID = true 時生效）。 */
        public static final double kDriveD = 0.0;
        /** 驅動停止速度門檻（m/s）。目標輪速低於此值時直接輸出 0 功率並維持輪角。 */
        public static final double kDriveStopSpeedThresholdMps = 0.001;

        // ===== Analog encoder 安全檢查（故障偵測與復原） =====

        /** 類比電壓合法邊界容許值（伏特）。允許讀值超出各輪 min/max 此範圍以容忍雜訊。 */
        public static final double kAnalogVoltageValidityMarginVolts = 0.02;
        /** 單一控制迴圈允許的最大角度變化量（弧度）。超過此值視為類比突波（spike）並剔除。 */
        public static final double kAnalogMaxDeltaRadPerLoop = Math.toRadians(45.0);
        /** 連續無效讀值次數門檻：達此次數進入 FAULT 鎖停全車；復原時亦需連續達此次數有效讀值。 */
        public static final int kAnalogInvalidSampleThreshold = 3;
    }

    public static final class DriveConstants {
        private DriveConstants() {
        }

        // ===== Hardware Map 裝置名稱 =====

        /** 左前 (FL) 驅動馬達在 HardwareMap 中的名稱。 */
        public static final String kFrontLeftDriveMotorName = "lf";
        /** 右前 (FR) 驅動馬達在 HardwareMap 中的名稱。 */
        public static final String kFrontRightDriveMotorName = "rf";
        /** 左後 (BL) 驅動馬達在 HardwareMap 中的名稱。 */
        public static final String kBackLeftDriveMotorName = "lb";
        /** 右後 (BR) 驅動馬達在 HardwareMap 中的名稱。 */
        public static final String kBackRightDriveMotorName = "rb";

        /** 左前 (FL) 轉向 CRServo 在 HardwareMap 中的名稱。 */
        public static final String kFrontLeftTurningServoName = "lfTurn";
        /** 右前 (FR) 轉向 CRServo 在 HardwareMap 中的名稱。 */
        public static final String kFrontRightTurningServoName = "rfTurn";
        /** 左後 (BL) 轉向 CRServo 在 HardwareMap 中的名稱。 */
        public static final String kBackLeftTurningServoName = "lbTurn";
        /** 右後 (BR) 轉向 CRServo 在 HardwareMap 中的名稱。 */
        public static final String kBackRightTurningServoName = "rbTurn";

        /** 左前 (FL) 類比絕對編碼器在 HardwareMap 中的名稱。 */
        public static final String kFrontLeftAbsoluteEncoderName = "lfTurnEncoder";
        /** 右前 (FR) 類比絕對編碼器在 HardwareMap 中的名稱。 */
        public static final String kFrontRightAbsoluteEncoderName = "rfTurnEncoder";
        /** 左後 (BL) 類比絕對編碼器在 HardwareMap 中的名稱。 */
        public static final String kBackLeftAbsoluteEncoderName = "lbTurnEncoder";
        /** 右後 (BR) 類比絕對編碼器在 HardwareMap 中的名稱。 */
        public static final String kBackRightAbsoluteEncoderName = "rbTurnEncoder";

        /** Control Hub 內建 IMU 在 HardwareMap 中的名稱（Pedro 模式下不使用，僅供獨立 TeleOp）。 */
        public static final String kImuName = "imu";

        // ===== 硬體反向設定 =====

        /** 左前 (FL) 驅動馬達是否反轉（true = REVERSE，false = FORWARD）。 */
        public static final boolean kFrontLeftDriveReversed = true;
        /** 右前 (FR) 驅動馬達是否反轉（true = REVERSE，false = FORWARD）。 */
        public static final boolean kFrontRightDriveReversed = false;
        /** 左後 (BL) 驅動馬達是否反轉（true = REVERSE，false = FORWARD）。 */
        public static final boolean kBackLeftDriveReversed = true;
        /** 右後 (BR) 驅動馬達是否反轉（true = REVERSE，false = FORWARD）。 */
        public static final boolean kBackRightDriveReversed = false;

        /**
         * 全域轉向感測器／伺服鏡像開關。
         * 本系統慣例為「俯視逆時針（CCW）= 正角度」，當實體編碼器為順時針遞增時設為 true，
         * 同步反轉編碼器讀值與 CRServo 方向（變更後需重跑 _4_Swerve Auto Set Offset）。
         */
        public static final boolean kSteeringSensorsMirrored = true;

        /** 左前 (FL) 轉向 CRServo 是否反轉（須與對應編碼器方向一致，否則 PID 會發散）。 */
        public static final boolean kFrontLeftTurningServoReversed = kSteeringSensorsMirrored;
        /** 右前 (FR) 轉向 CRServo 是否反轉。 */
        public static final boolean kFrontRightTurningServoReversed = kSteeringSensorsMirrored;
        /** 左後 (BL) 轉向 CRServo 是否反轉。 */
        public static final boolean kBackLeftTurningServoReversed = kSteeringSensorsMirrored;
        /** 右後 (BR) 轉向 CRServo 是否反轉。 */
        public static final boolean kBackRightTurningServoReversed = kSteeringSensorsMirrored;

        /** 左前 (FL) 類比編碼器角度方向是否反轉（跑 _3_Swerve Encoder Direction Test 驗證 CCW 為正）。 */
        public static final boolean kFrontLeftAnalogReversed = kSteeringSensorsMirrored;
        /** 右前 (FR) 類比編碼器角度方向是否反轉。 */
        public static final boolean kFrontRightAnalogReversed = kSteeringSensorsMirrored;
        /** 左後 (BL) 類比編碼器角度方向是否反轉。 */
        public static final boolean kBackLeftAnalogReversed = kSteeringSensorsMirrored;
        /** 右後 (BR) 類比編碼器角度方向是否反轉。 */
        public static final boolean kBackRightAnalogReversed = kSteeringSensorsMirrored;

        // ===== 每顆類比編碼器的獨立電壓校正（由 _2_Swerve Analog Min Max Tuner 量測填入） =====

        /** 左前 (FL) 類比編碼器實測最小電壓（伏特）。 */
        public static final double kFrontLeftAnalogMinVolts = 0.004;
        /** 左前 (FL) 類比編碼器實測最大電壓（伏特）。 */
        public static final double kFrontLeftAnalogMaxVolts = 3.197;
        /** 右前 (FR) 類比編碼器實測最小電壓（伏特）。 */
        public static final double kFrontRightAnalogMinVolts = 0.002;
        /** 右前 (FR) 類比編碼器實測最大電壓（伏特）。 */
        public static final double kFrontRightAnalogMaxVolts = 3.185;
        /** 左後 (BL) 類比編碼器實測最小電壓（伏特）。 */
        public static final double kBackLeftAnalogMinVolts = 0.006;
        /** 左後 (BL) 類比編碼器實測最大電壓（伏特）。 */
        public static final double kBackLeftAnalogMaxVolts = 3.184;
        /** 右後 (BR) 類比編碼器實測最小電壓（伏特）。 */
        public static final double kBackRightAnalogMinVolts = 0.001;
        /** 右後 (BR) 類比編碼器實測最大電壓（伏特）。 */
        public static final double kBackRightAnalogMaxVolts = 3.192;

        // ===== Offset Fallback（SharedPreferences 無校正存檔時使用的預設零點偏移，單位：弧度） =====

        /** 左前 (FL) 備援零點偏移（弧度）。正式使用請以 _4_Swerve Auto Set Offset 存檔覆蓋。 */
        public static final double kFrontLeftFallbackOffsetRad = Math.toRadians(134.7);
        /** 右前 (FR) 備援零點偏移（弧度）。 */
        public static final double kFrontRightFallbackOffsetRad = Math.toRadians(178.2);
        /** 左後 (BL) 備援零點偏移（弧度）。 */
        public static final double kBackLeftFallbackOffsetRad = Math.toRadians(148.1);
        /** 右後 (BR) 備援零點偏移（弧度）。 */
        public static final double kBackRightFallbackOffsetRad = Math.toRadians(-116.0);

        // ===== 底盤幾何尺寸 =====

        /** 左右輪距（公尺，左輪中心到右輪中心的距離），影響原地旋轉的輪角計算。 */
        public static final double kTrackWidthMeters = 0.1310 * 2;
        /** 前後軸距（公尺，前輪中心到後輪中心的距離），影響原地旋轉的輪角計算。 */
        public static final double kWheelBaseMeters = 0.1125 * 2;

        // ===== 物理最高速與駕駛速度／加速度限制 =====

        /** 驅動馬達空轉最高轉速（RPM，例如 6000 RPM 裸馬達）。 */
        public static final double kMotorFreeSpeedRpm = 6000.0;
        /** 理論物理最大平移速度（m/s），代表驅動功率 1.0 對應的輪速。 */
        public static final double kPhysicalMaxSpeedMetersPerSecond =
                kMotorFreeSpeedRpm / 60.0 * ModuleConstants.kDriveGearRatio
                        * Math.PI * ModuleConstants.kWheelDiameterMeters;
        /** 理論物理最大角速度（rad/s），由最大輪速除以底盤半徑計算（v_max / r）。 */
        public static final double kPhysicalMaxAngularSpeedRadiansPerSecond =
                kPhysicalMaxSpeedMetersPerSecond / Math.hypot(kTrackWidthMeters / 2.0, kWheelBaseMeters / 2.0);
        /** TeleOp 平移最大速度上限（m/s）。 */
        public static final double kTeleDriveMaxSpeedMetersPerSecond = kPhysicalMaxSpeedMetersPerSecond;
        /** TeleOp 旋轉最大角速度上限（rad/s）。 */
        public static final double kTeleDriveMaxAngularSpeedRadiansPerSecond =
                kPhysicalMaxAngularSpeedRadiansPerSecond;

        /** TeleOp 平移輸入斜率限制（每秒最大輸入變化量，供 SlewRateLimiter 使用）。 */
        public static final double kTeleDriveMaxAccelerationUnitsPerSecond = 4.0;
        /** TeleOp 旋轉輸入斜率限制（每秒最大輸入變化量，供 SlewRateLimiter 使用）。 */
        public static final double kTeleDriveMaxAngularAccelerationUnitsPerSecond = 4.0;

        // ===== Control Hub IMU 安裝方向 =====

        /** Control Hub Logo 朝向（僅在啟用 Control Hub IMU 時使用）。 */
        public static final RevHubOrientationOnRobot.LogoFacingDirection kImuLogoFacingDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
        /** Control Hub USB 埠朝向（僅在啟用 Control Hub IMU 時使用）。 */
        public static final RevHubOrientationOnRobot.UsbFacingDirection kImuUsbFacingDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    }

    public static final class CalibrationConstants {
        private CalibrationConstants() {
        }

        /** Android SharedPreferences 檔案名稱，用來持久化儲存四輪零點偏移（重開機不遺失）。 */
        public static final String kPrefsName = "GearRatio1SwerveOffsets_CcwPositive";
        /** 左前 (FL) 零點偏移（弧度）在 SharedPreferences 中的鍵名。 */
        public static final String kFrontLeftOffsetKey = "front_left_forward_offset_rad";
        /** 右前 (FR) 零點偏移（弧度）在 SharedPreferences 中的鍵名。 */
        public static final String kFrontRightOffsetKey = "front_right_forward_offset_rad";
        /** 左後 (BL) 零點偏移（弧度）在 SharedPreferences 中的鍵名。 */
        public static final String kBackLeftOffsetKey = "back_left_forward_offset_rad";
        /** 右後 (BR) 零點偏移（弧度）在 SharedPreferences 中的鍵名。 */
        public static final String kBackRightOffsetKey = "back_right_forward_offset_rad";
    }

    /** goBILDA Pinpoint 定位模組設定（供 Pedro Pathing Localizer 使用）。 */
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");                                                             // Pinpoint 在 HardwareMap 中的 I2C 裝置名稱
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);         // 使用的 goBILDA 里程輪型號（4-Bar Pod）
        c.xPodOffset.set(2.501);                                                            // X（前進）里程輪相對旋轉中心的側向偏移（英吋）
        c.yPodOffset.set(-1.832);                                                           // Y（側移）里程輪相對旋轉中心的前後偏移（英吋）
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);               // X（前進）里程輪編碼器方向
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);               // Y（側移）里程輪編碼器方向
        c.globalDistanceUnit.set(DistanceUnit.INCH);                                        // 全域場地座標輸出單位（英吋）
        c.offsetUnits.set(DistanceUnit.INCH);                                               // 上述 xPodOffset / yPodOffset 的量測單位（英吋）
    });

    /** Pedro Pathing Foresight 路徑追蹤演算法參數（由 SwerveForesightTuner 自動量測產生）。 */
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.23541959370292453);    // 前進方向大誤差區段比例控制器
                Controller secondaryTranslationalForward = Controller.proportional(0.08698124934583257);  // 前進方向小誤差區段比例控制器
                Controller primaryTranslationalLateral = Controller.proportional(2.577304971529102);      // 側移方向大誤差區段比例控制器
                Controller secondaryTranslationalLateral = Controller.proportional(0.9522453201228248);   // 側移方向小誤差區段比例控制器

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward)); // 前進分段平移控制器（切換門檻 2.5 in）
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));  // 側移分段平移控制器（切換門檻 2.5 in）

                c.coast.set(Controller.proportionalFeedforward(0.016617830652098157));              // 滑行（Coast）階段速度前饋係數
                c.brake.set(Controller.proportionalFeedforward(0.014125156054283433));              // 煞車（Brake）階段速度前饋係數

                c.headingFeedback.set(Controller.proportional(3.2735042704636457));                 // 航向誤差比例回饋增益
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03759104837170527, 0.024222314017444686)); // 航向減速煞車係數 (linear, quadratic)

                c.linearBrakeCoefficients.set(Matrix.diag(0.03648130466954876, 0.05665125883056756));          // 平移線性煞車係數矩陣 (forward, strafe)
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0030753578209755726, -4.67502187698038E-4));    // 平移二次煞車係數矩陣 (forward, strafe)

                c.maxAchievableForwardVelocity.set(48.71563607611291);                              // 實測最大前進速度（in/s）
                c.maxAchievableStrafeVelocity.set(43.583072941268746);                              // 實測最大側移速度（in/s）
                c.naturalForwardDeceleration.set(70.09391222343754);                                // 實測前進自然減速度（in/s²）
                c.naturalStrafeDeceleration.set(101.05547894517954);                                // 實測側移自然減速度（in/s²）
            }
    );

    /** 建立橋接自研 SwerveSubsystem 的 Pedro Drivetrain 實例。 */
    public static Drivetrain createSwerve(HardwareMap h) {
        return new Swerve(h);
    }

    /** 建立完整的 Pedro Follower（PinpointLocalizer + swerveBridge.Swerve + Foresight）。 */
    public static Follower create(HardwareMap h) {
        return new Follower(new PinpointLocalizer(h, localizerConfig), createSwerve(h), new Foresight(foresightConfig));
    }
}
