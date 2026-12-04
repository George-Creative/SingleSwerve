package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.config.util.TurretConfig;

public class Turret extends OpBehavior {
    TurretConfig config;
    private Turret(TurretConfig config){
        this.config = config;
    }
    private static Turret m_instance;
    static {
        m_instance = new Turret(Config.turretConfig);
        OpObject.RegisterGlobalBehavior(m_instance);
    }
    public static Turret getInstance(){
        return m_instance;
    }

    private Servo m_turret;
    private double m_lastPosition;

    @Override
    public void Init() {
        m_turret = m_object.hardwareMap.get(Servo.class, Config.turret.name);
        m_lastPosition = Range.clip(config.TURRET_CENTER, config.MIN_POSITION, config.MAX_POSITION);
        m_turret.setPosition(m_lastPosition);
    }

    @Override
    public void Start() {

    }

    @Override
    public void Loop() {
        if (m_turret == null) {
            return;
        }
        double turretTheta = Math.toDegrees(AimTarget.getInstance().turretTheta());
        double targetPosition = resolveServoPosition(turretTheta);
        m_lastPosition = targetPosition;
        if(Config.isTurretEnable) {
            m_turret.setPosition(targetPosition);
        }
    }

    /**
     * 同時評估 turretTheta 及 ±360° 等價角：
     * 1. 若有多個合法解（重疊區），選離上一次位置最近者以避免邊界來回抖動。
     * 2. 若僅有一個合法解（如 TurretCenter=0.8 時的負角區），自動從另一側跨圈對準。
     * 3. 若皆超出限位，選距離限位邊界最近的解並截斷於 [MIN_POSITION, MAX_POSITION]。
     */
    private double resolveServoPosition(double turretDeg) {
        boolean foundValid = false;
        double bestValidPos = m_lastPosition;
        double bestValidDist = Double.POSITIVE_INFINITY;

        double bestFallbackPos = m_lastPosition;
        double bestFallbackOvershoot = Double.POSITIVE_INFINITY;

        for (int k = -1; k <= 1; k++) {
            double candidateDeg = turretDeg + 360.0 * k;
            double candidatePos = config.TURRET_CENTER + (config.DIRECTION * candidateDeg * config.GEAR_RATIO) / config.SERVO_RANGE_DEG;

            if (candidatePos >= config.MIN_POSITION && candidatePos <= config.MAX_POSITION) {
                double dist = Math.abs(candidatePos - m_lastPosition);
                if (!foundValid || dist < bestValidDist) {
                    foundValid = true;
                    bestValidDist = dist;
                    bestValidPos = candidatePos;
                }
            } else if (!foundValid) {
                double clipped = Range.clip(candidatePos, config.MIN_POSITION, config.MAX_POSITION);
                double overshoot = Math.abs(candidatePos - clipped);
                if (overshoot < bestFallbackOvershoot) {
                    bestFallbackOvershoot = overshoot;
                    bestFallbackPos = clipped;
                }
            }
        }

        return foundValid ? bestValidPos : bestFallbackPos;
    }

    @Override
    public void Stop() {
        m_turret = null;
    }
}
