package org.firstinspires.ftc.teamcode.config.util;

public class TurretConfig {
    public double MIN_POSITION = 0.0;
    public double MAX_POSITION = 1.0;
    public double DIRECTION = -1.0;
    public double GEAR_RATIO = 10.0 / 11.0; // 炮台齒數 ÷ Servo 齒數
    public double SERVO_RANGE_DEG = 350.0;
    public double TURRET_CENTER = 0.9;
    // 機器人距離目標點小於此距離（inch）時，不重新計算 atan2，避免在原點附近因雜訊抽搐
    public double MIN_AIM_DISTANCE = 1.0;
    // 砲台旋轉軸心相對機器人中心的安裝偏移（inch；車體座標：前為 +X、左為 +Y）
    public double TURRET_OFFSET_X = -1.5;
    public double TURRET_OFFSET_Y = 0.0;
    public TurretConfig MIN_POSITION(double MIN_POSITION){
        this.MIN_POSITION = MIN_POSITION;
        return this;
    }
    public TurretConfig MAX_POSITION(double MAX_POSITION){
        this.MAX_POSITION = MAX_POSITION;
        return this;
    }
    public TurretConfig DIRECTION(double DIRECTION){
        this.DIRECTION = DIRECTION;
        return this;
    }
    public TurretConfig GEAR_RATIO(double GEAR_RATIO){
        this.GEAR_RATIO = GEAR_RATIO;
        return this;
    }
    public TurretConfig SERVO_RANGE_DEG(double SERVO_RANGE_DEG){
        this.SERVO_RANGE_DEG = SERVO_RANGE_DEG;
        return this;
    }
    public TurretConfig TURRET_CENTER(double TURRET_CENTER){
        this.TURRET_CENTER = TURRET_CENTER;
        return this;
    }
    public TurretConfig MIN_AIM_DISTANCE(double MIN_AIM_DISTANCE){
        this.MIN_AIM_DISTANCE = MIN_AIM_DISTANCE;
        return this;
    }
    public TurretConfig TURRET_OFFSET_X(double TURRET_OFFSET_X){
        this.TURRET_OFFSET_X = TURRET_OFFSET_X;
        return this;
    }
    public TurretConfig TURRET_OFFSET_Y(double TURRET_OFFSET_Y){
        this.TURRET_OFFSET_Y = TURRET_OFFSET_Y;
        return this;
    }

}
