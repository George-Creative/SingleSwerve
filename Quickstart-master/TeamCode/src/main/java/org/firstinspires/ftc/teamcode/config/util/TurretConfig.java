package org.firstinspires.ftc.teamcode.config.util;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class TurretConfig {
    // 硬體與方向設定（CRServo + 裝在 Servo 軸上的 Axon 類比編碼器）
    public String ENCODER_NAME = "turnEncoder";
    public DcMotorSimple.Direction SERVO_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public double DIRECTION = -1.0;        // 編碼器角度方向：+1 或 -1，使炮台逆時針轉時 turretDeg 遞增
    public double GEAR_RATIO = 10.0 / 11.0; // 炮台齒數 ÷ Servo 齒數

    // Axon 類比編碼器校正參數
    public double ANALOG_MIN_VOLTAGE = 0.0;
    public double ANALOG_MAX_VOLTAGE = 3.2;
    public double ZERO_SERVO_DEG = 0.0;    // 炮台朝正前方 (0°) 時，Servo 軸類比編碼器的原始角度 [0, 360)

    // 炮台旋轉軟限位：預設 ±270°（總範圍 540°），超過邊界自動反轉 360° 退回避免扯線
    public double MIN_ANGLE_DEG = -270.0;
    public double MAX_ANGLE_DEG = 270.0;

    // CRServo 角度閉迴路控制參數（誤差單位：度）
    public double KP = 0.012;
    public double KI = 0.0;
    public double KD = 0.0003;
    public double KS = 0.04;               // 靜摩擦前饋（超出死區時加上，幫助克服靜摩擦）
    public double ANGLE_TOLERANCE_DEG = 1.5; // 到位死區（度），誤差小於此值時停止輸出避免抖動
    public double MAX_POWER = 0.8;         // CRServo 最大輸出功率 (0 ~ 1)

    // 瞄準幾何參數
    // 機器人距離目標點小於此距離（inch）時，不重新計算 atan2，避免在原點附近因雜訊抽搐
    public double MIN_AIM_DISTANCE = 1.0;
    // 砲台旋轉軸心相對機器人中心的安裝偏移（inch；車體座標：前為 +X、左為 +Y）
    public double TURRET_OFFSET_X = -1.5;
    public double TURRET_OFFSET_Y = 0.0;

    public TurretConfig ENCODER_NAME(String ENCODER_NAME) {
        this.ENCODER_NAME = ENCODER_NAME;
        return this;
    }

    public TurretConfig SERVO_DIRECTION(DcMotorSimple.Direction SERVO_DIRECTION) {
        this.SERVO_DIRECTION = SERVO_DIRECTION;
        return this;
    }

    public TurretConfig DIRECTION(double DIRECTION) {
        this.DIRECTION = DIRECTION;
        return this;
    }

    public TurretConfig GEAR_RATIO(double GEAR_RATIO) {
        this.GEAR_RATIO = GEAR_RATIO;
        return this;
    }

    public TurretConfig ANALOG_MIN_VOLTAGE(double ANALOG_MIN_VOLTAGE) {
        this.ANALOG_MIN_VOLTAGE = ANALOG_MIN_VOLTAGE;
        return this;
    }

    public TurretConfig ANALOG_MAX_VOLTAGE(double ANALOG_MAX_VOLTAGE) {
        this.ANALOG_MAX_VOLTAGE = ANALOG_MAX_VOLTAGE;
        return this;
    }

    public TurretConfig ZERO_SERVO_DEG(double ZERO_SERVO_DEG) {
        this.ZERO_SERVO_DEG = ZERO_SERVO_DEG;
        return this;
    }

    public TurretConfig MIN_ANGLE_DEG(double MIN_ANGLE_DEG) {
        this.MIN_ANGLE_DEG = MIN_ANGLE_DEG;
        return this;
    }

    public TurretConfig MAX_ANGLE_DEG(double MAX_ANGLE_DEG) {
        this.MAX_ANGLE_DEG = MAX_ANGLE_DEG;
        return this;
    }

    public TurretConfig KP(double KP) {
        this.KP = KP;
        return this;
    }

    public TurretConfig KI(double KI) {
        this.KI = KI;
        return this;
    }

    public TurretConfig KD(double KD) {
        this.KD = KD;
        return this;
    }

    public TurretConfig KS(double KS) {
        this.KS = KS;
        return this;
    }

    public TurretConfig ANGLE_TOLERANCE_DEG(double ANGLE_TOLERANCE_DEG) {
        this.ANGLE_TOLERANCE_DEG = ANGLE_TOLERANCE_DEG;
        return this;
    }

    public TurretConfig MAX_POWER(double MAX_POWER) {
        this.MAX_POWER = MAX_POWER;
        return this;
    }

    public TurretConfig MIN_AIM_DISTANCE(double MIN_AIM_DISTANCE) {
        this.MIN_AIM_DISTANCE = MIN_AIM_DISTANCE;
        return this;
    }

    public TurretConfig TURRET_OFFSET_X(double TURRET_OFFSET_X) {
        this.TURRET_OFFSET_X = TURRET_OFFSET_X;
        return this;
    }

    public TurretConfig TURRET_OFFSET_Y(double TURRET_OFFSET_Y) {
        this.TURRET_OFFSET_Y = TURRET_OFFSET_Y;
        return this;
    }
}
