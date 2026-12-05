package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.arch.utils.PIDFController;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.config.util.TurretConfig;

import java.util.Locale;

/**
 * CRServo + Axon 類比編碼器（安裝於 Servo 軸）閉迴路炮台控制：
 * 1. 透過連續跨界解捲（unwrap）追蹤多圈 Servo 角度，再依齒輪比換算炮台連續角度。
 * 2. 允許炮台在 [MIN_ANGLE_DEG, MAX_ANGLE_DEG]（預設 ±270°，總範圍 540°）內追蹤目標。
 * 3. 當目標超過 ±270° 或炮台抵達邊界時，自動反轉 360° 退回另一側等價角，並鎖定退回過程避免邊界抖動與扯線。
 */
public class Turret extends OpBehavior {
    private static final double UNWIND_DONE_TOLERANCE_DEG = 25.0;
    private static final double SAVED_STATE_MATCH_TOLERANCE_DEG = 30.0;

    private final TurretConfig config;
    private final PIDFController pid;

    private Turret(TurretConfig config) {
        this.config = config;
        this.pid = new PIDFController(config.KP, config.KI, config.KD, 0.0);
    }

    private static Turret m_instance;

    static {
        m_instance = new Turret(Config.turretConfig);
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    public static Turret getInstance() {
        return m_instance;
    }

    // 跨 OpMode（如 Auto -> TeleOp）保留多圈狀態，避免換場後誤判圈數導致扯線
    private static boolean s_hasSavedState = false;
    private static double s_savedRawServoDeg = 0.0;
    private static double s_savedUnwrappedServoDeg = 0.0;

    private CRServo m_turret;
    private AnalogInput m_encoder;

    private boolean m_angleInitialized = false;
    private double m_prevRawServoDeg = 0.0;
    private double m_unwrappedServoDeg = 0.0;
    private double m_currentTurretDeg = 0.0;
    private double m_targetTurretDeg = 0.0;
    private boolean m_isUnwinding = false;

    @Override
    public void Init() {
        m_turret = m_object.hardwareMap.get(CRServo.class, Config.turret.name);
        m_turret.setDirection(config.SERVO_DIRECTION);
        // 喚醒 Servo Hub 供電，讓 Axon 類比編碼器開始輸出電壓
        m_turret.setPower(0.0);

        m_encoder = m_object.hardwareMap.get(AnalogInput.class, config.ENCODER_NAME);
        m_angleInitialized = false;
        m_isUnwinding = false;
        syncPidConfig();
        pid.reset();
    }

    @Override
    public void Start() {
        initializeAngleTracking();
        m_targetTurretDeg = m_currentTurretDeg;
        m_isUnwinding = false;
        syncPidConfig();
        pid.reset();
    }

    @Override
    public void Loop() {
        if (m_turret == null || m_encoder == null) {
            return;
        }
        if (!m_angleInitialized) {
            initializeAngleTracking();
            m_targetTurretDeg = m_currentTurretDeg;
        } else {
            updateAngleTracking();
        }

        double desiredDeg = wrapSigned180(Math.toDegrees(AimTarget.getInstance().turretTheta()));
        m_targetTurretDeg = resolveTargetAngle(desiredDeg);

        if (!Config.isTurretEnable) {
            m_turret.setPower(0.0);
            pid.reset();
            return;
        }

        syncPidConfig();
        double maxPower = Range.clip(Math.abs(config.MAX_POWER), 0.0, 1.0);
        double errorDeg = m_targetTurretDeg - m_currentTurretDeg;
        double power;

        if (!m_isUnwinding && Math.abs(errorDeg) <= Math.max(0.0, config.ANGLE_TOLERANCE_DEG)) {
            power = 0.0;
            pid.reset();
        } else {
            double pidOut = pid.calculate(m_targetTurretDeg, m_currentTurretDeg);
            double ff = Math.signum(errorDeg) * Math.abs(config.KS);
            power = Range.clip(pidOut + ff, -maxPower, maxPower);
        }

        // 硬性防扯線保護：若已觸及或超過 ±270° 邊界，禁止再朝外側輸出功率
        if (m_currentTurretDeg >= config.MAX_ANGLE_DEG && power > 0.0) {
            power = 0.0;
        } else if (m_currentTurretDeg <= config.MIN_ANGLE_DEG && power < 0.0) {
            power = 0.0;
        }

        m_turret.setPower(power);

        Debug.Log(String.format(Locale.US, "turret: cur=%.1f° tgt=%.1f°%s",
                m_currentTurretDeg, m_targetTurretDeg, m_isUnwinding ? " [UNWIND]" : ""));
    }

    @Override
    public void Stop() {
        if (m_angleInitialized) {
            s_hasSavedState = true;
            s_savedRawServoDeg = m_prevRawServoDeg;
            s_savedUnwrappedServoDeg = m_unwrappedServoDeg;
        }
        if (m_turret != null) {
            m_turret.setPower(0.0);
            m_turret = null;
        }
        m_encoder = null;
        m_angleInitialized = false;
        m_isUnwinding = false;
        pid.reset();
    }

    /** 手動清除跨 OpMode 記憶的多圈狀態（例如手動將炮台轉回正前方後呼叫） */
    public static void clearSavedAngleState() {
        s_hasSavedState = false;
        s_savedRawServoDeg = 0.0;
        s_savedUnwrappedServoDeg = 0.0;
    }

    public double getCurrentAngleDeg() {
        return m_currentTurretDeg;
    }

    public double getTargetAngleDeg() {
        return m_targetTurretDeg;
    }

    public boolean isUnwinding() {
        return m_isUnwinding;
    }

    public boolean isAtTarget(double toleranceDeg) {
        return !m_isUnwinding && Math.abs(m_targetTurretDeg - m_currentTurretDeg) <= toleranceDeg;
    }

    private void initializeAngleTracking() {
        if (m_encoder == null) {
            return;
        }
        double rawServoDeg = readRawServoDeg();
        m_prevRawServoDeg = rawServoDeg;

        if (s_hasSavedState
                && Math.abs(wrapSigned180(rawServoDeg - s_savedRawServoDeg)) < SAVED_STATE_MATCH_TOLERANCE_DEG) {
            // 延續前一個 OpMode 結束時的多圈角度（如 Auto -> TeleOp）
            m_unwrappedServoDeg = s_savedUnwrappedServoDeg + wrapSigned180(rawServoDeg - s_savedRawServoDeg);
        } else {
            // 假設開機時炮台位於中心 ±180°（Servo 軸）內
            m_unwrappedServoDeg = wrapSigned180(rawServoDeg - config.ZERO_SERVO_DEG);
        }

        m_currentTurretDeg = servoToTurretDeg(m_unwrappedServoDeg);
        m_angleInitialized = true;
    }

    private void updateAngleTracking() {
        double rawServoDeg = readRawServoDeg();
        double deltaServoDeg = wrapSigned180(rawServoDeg - m_prevRawServoDeg);
        m_unwrappedServoDeg += deltaServoDeg;
        m_prevRawServoDeg = rawServoDeg;
        m_currentTurretDeg = servoToTurretDeg(m_unwrappedServoDeg);
    }

    private double readRawServoDeg() {
        double v = m_encoder.getVoltage();
        double vMin = config.ANALOG_MIN_VOLTAGE;
        double vMax = config.ANALOG_MAX_VOLTAGE;
        double span = Math.max(0.1, vMax - vMin);
        double norm = Range.clip((v - vMin) / span, 0.0, 1.0);
        return norm * 360.0;
    }

    private double servoToTurretDeg(double servoDeg) {
        double gearRatio = (Math.abs(config.GEAR_RATIO) > 1e-6) ? config.GEAR_RATIO : 1.0;
        double dir = (config.DIRECTION >= 0.0) ? 1.0 : -1.0;
        return (dir * servoDeg) / gearRatio;
    }

    /**
     * 在 [MIN_ANGLE_DEG, MAX_ANGLE_DEG]（預設 ±270°，總範圍 540°）內選擇等價目標角：
     * 1. 若炮台已觸及或超過 ±270° 邊界，強制選擇往內側退回的等價角並進入退回鎖定 (m_isUnwinding)。
     * 2. 若需跨 360° 退回（距離 > 180°），鎖定退回分支直至接近目標，防止在邊界反覆抖動。
     * 3. 一般狀態下選擇範圍內距離目前角度最近的等價解。
     */
    private double resolveTargetAngle(double desiredDeg) {
        double minDeg = Math.min(config.MIN_ANGLE_DEG, config.MAX_ANGLE_DEG);
        double maxDeg = Math.max(config.MIN_ANGLE_DEG, config.MAX_ANGLE_DEG);

        // 若實體角度已觸及／超出 ±270° 上下限，強制往回退向內側等價角
        if (m_currentTurretDeg >= maxDeg) {
            m_isUnwinding = true;
            double safeUpper = Math.max(minDeg, maxDeg - 90.0);
            return pickBestEquivalent(desiredDeg, minDeg, safeUpper, 0.0);
        }
        if (m_currentTurretDeg <= minDeg) {
            m_isUnwinding = true;
            double safeLower = Math.min(maxDeg, minDeg + 90.0);
            return pickBestEquivalent(desiredDeg, safeLower, maxDeg, 0.0);
        }

        if (m_isUnwinding && Math.abs(m_targetTurretDeg - m_currentTurretDeg) <= UNWIND_DONE_TOLERANCE_DEG) {
            m_isUnwinding = false;
        }

        // 退回期間以「上一次退回目標」為基準追蹤移動目標，避免途中因微小抖動放棄退回
        double referenceDeg = m_isUnwinding ? m_targetTurretDeg : m_currentTurretDeg;
        double bestTarget = pickBestEquivalent(desiredDeg, minDeg, maxDeg, referenceDeg);

        if (!m_isUnwinding && Math.abs(bestTarget - m_currentTurretDeg) > 180.0) {
            m_isUnwinding = true;
        }

        return bestTarget;
    }

    private double pickBestEquivalent(double desiredDeg, double minDeg, double maxDeg, double referenceDeg) {
        boolean foundValid = false;
        double bestValid = Range.clip(referenceDeg, minDeg, maxDeg);
        double bestValidDist = Double.POSITIVE_INFINITY;

        double bestFallback = bestValid;
        double bestFallbackOvershoot = Double.POSITIVE_INFINITY;

        for (int k = -2; k <= 2; k++) {
            double candidate = desiredDeg + 360.0 * k;
            if (candidate >= minDeg && candidate <= maxDeg) {
                double dist = Math.abs(candidate - referenceDeg);
                if (!foundValid || dist < bestValidDist) {
                    foundValid = true;
                    bestValidDist = dist;
                    bestValid = candidate;
                }
            } else if (!foundValid) {
                double clipped = Range.clip(candidate, minDeg, maxDeg);
                double overshoot = Math.abs(candidate - clipped);
                if (overshoot < bestFallbackOvershoot) {
                    bestFallbackOvershoot = overshoot;
                    bestFallback = clipped;
                }
            }
        }

        return foundValid ? bestValid : bestFallback;
    }

    private void syncPidConfig() {
        double maxPower = Range.clip(Math.abs(config.MAX_POWER), 0.0, 1.0);
        pid.setCoefficients(config.KP, config.KI, config.KD, 0.0);
        pid.setOutputRange(-maxPower, maxPower);
    }

    private static double wrapSigned180(double deg) {
        double wrapped = ((deg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
        return wrapped;
    }
}
