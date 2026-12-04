package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.config.Config;

public class Flywheel extends OpBehavior {
    public static double ENCODER_TICKS_PER_REV = 28.0;

    private Flywheel() {
    }

    private static Flywheel m_instance;

    static {
        m_instance = new Flywheel();
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    public static Flywheel getInstance() {
        return m_instance;
    }

    private DcMotorEx m_flywheel;
    private double targetRPM;
    public boolean isRegular;

    @Override
    public void Init() {
        m_flywheel = m_object.hardwareMap.get(DcMotorEx.class, Config.flywheel.name);
        m_flywheel.setDirection(Config.flywheel.direction);
        m_flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        if (Config.flywheelPIDF != null
                && (Config.flywheelPIDF.p != 0 || Config.flywheelPIDF.i != 0
                || Config.flywheelPIDF.d != 0 || Config.flywheelPIDF.f != 0)) {
            m_flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, Config.flywheelPIDF);
        }
        m_flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        m_flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m_flywheel.setPower(0);

        // 重置單例狀態，避免跨 OpMode 殘留
        targetRPM = 0;
        isRegular = false;
    }

    @Override
    public void Start() {
        if (targetRPM != 0) {
            isRegular = true;
        }
    }

    @Override
    public void Loop() {
        if (m_flywheel == null) {
            return;
        }

        if (!isRegular) {
            double distance = AimTarget.getInstance().distance();

            if(Config.targetRPM != 0){
                targetRPM = Config.targetRPM;  //測試模式
            }else{
                targetRPM = getTargetRPM(distance);
            }

        }

        if (Config.isFlywheelEnable && targetRPM > 0) {
            m_flywheel.setVelocity(RPM2TickPerSec(targetRPM));
        } else {
            // 使用 setPower(0) 搭配 FLOAT 讓飛輪自然滑行停下，避免 setVelocity(0) 反轉急煞
            m_flywheel.setPower(0);
        }

//        Debug.Log("target RPM", targetRPM);
        Debug.Log("current RPM", TickPerSec2RPM(m_flywheel.getVelocity()));
    }

    @Override
    public void Stop() {
        if (m_flywheel != null) {
            m_flywheel.setPower(0);
            m_flywheel = null;
        }
        targetRPM = 0;
        isRegular = false;
    }

    public void setTargetRPM(double RPM) {
        targetRPM = RPM;
        isRegular = (RPM != 0);
    }

    public double getCurrentRPM() {
        if (m_flywheel == null) {
            return 0.0;
        }
        return TickPerSec2RPM(m_flywheel.getVelocity());
    }

    private double RPM2TickPerSec(double RPM) {
        double ticksPerRev = Math.max(1.0, ENCODER_TICKS_PER_REV);
        return RPM / 60.0 * ticksPerRev;
    }

    private double TickPerSec2RPM(double tickPerSec) {
        double ticksPerRev = Math.max(1.0, ENCODER_TICKS_PER_REV);
        return tickPerSec * 60.0 / ticksPerRev;
    }


    // 線性插值查表（距離單位：inch -> 飛輪轉速：RPM）
    private static final double[] DIST_TABLE = {36.0, 37.0, 39.0, 42.0, 44.0, 48.0, 49.0, 50.0, 51.0, 61.0};
    private static final double[] RPM_TABLE = {3375.0, 3375.0, 3375.0, 3380.0, 3380.0, 3390.0, 3530.0, 3470.0, 3480.0, 3670.0};

    public static double getTargetRPM(double distanceInch) {
        if (distanceInch <= DIST_TABLE[0]) return RPM_TABLE[0];
        int last = DIST_TABLE.length - 1;
        if (distanceInch >= DIST_TABLE[last]) return RPM_TABLE[last];
        for (int i = 0; i < last; i++) {
            if (distanceInch >= DIST_TABLE[i] && distanceInch <= DIST_TABLE[i + 1]) {
                double t = (distanceInch - DIST_TABLE[i]) / (DIST_TABLE[i + 1] - DIST_TABLE[i]);
                return RPM_TABLE[i] + t * (RPM_TABLE[i + 1] - RPM_TABLE[i]);
            }
        }
        return RPM_TABLE[last];
    }

    // 二次多項式擬合（R^2 = 1.00000）
//    public static double getTargetRPM(double d) {
//        double rpm = (0.740385) * d * d + (-15.1538) * d + (2221.54);
//        return com.qualcomm.robotcore.util.Range.clip(rpm, 1500.0, 5200.0);
//    }

    // 線性回歸擬合（R^2 = 1.00000）
//    public static double getTargetRPM(double d) {
//        double rpm = (50.0000) * d + (800.00);
//        return com.qualcomm.robotcore.util.Range.clip(rpm, 1500.0, 5200.0);
//    }
}