package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.arch.utils.PIDFController;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.config.util.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

import java.util.List;
import java.util.Locale;

/**
 * CR 模式炮台校正工具（校正零點、Analog Min/Max、轉向方向與 ±270° 退回測試）
 *
 * 使用步驟：
 * 1. 先將炮台轉到正前方 (0°)，抄下畫面顯示的 rawServoDeg 填入 Config.turretConfig.ZERO_SERVO_DEG(...)。
 * 2. 用左搖桿左右慢轉一圈以上，抄下 minV / maxV 填入 ANALOG_MIN_VOLTAGE / ANALOG_MAX_VOLTAGE。
 * 3. 往左推搖桿（正功率）：確認炮台是「逆時針 (CCW)」轉、且 turretDeg 遞增；
 *    - 若炮台轉向反了 -> 反轉 SERVO_DIRECTION
 *    - 若 turretDeg 方向反了 -> 切換 DIRECTION (+1 / -1)
 * 4. 按住 A 鍵可測試 PID 追蹤 testTargetDeg（可在 Panels 即時改目標角與 kP/kD/kS，測試 ±270° 退回）。
 * 5. 按 X 鍵重置 minV/maxV 並將目前位置歸零為 0° 方便測試。
 */
@Configurable
@TeleOp(name = "轉盤CR零點與PID調適", group = "tuner")
public class TurretCenterTuner extends OpMode {
    public static double manualMaxPower = 0.35;
    public static double testTargetDeg = 0.0;
    public static double kP = 0.012;
    public static double kI = 0.0;
    public static double kD = 0.0003;
    public static double kS = 0.04;

    private CRServo turret;
    private AnalogInput encoder;
    private List<LynxModule> lynxModules;
    private TelemetryManager panelsTelemetry;
    private PIDFController pid;

    private double minV = 5.0;
    private double maxV = 0.0;
    private boolean angleInit = false;
    private double prevRawServoDeg = 0.0;
    private double unwrappedServoDeg = 0.0;
    private double turretDeg = 0.0;

    @Override
    public void init() {
        TurretConfig cfg = Config.turretConfig;
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        lynxModules = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : lynxModules) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        turret = hardwareMap.get(CRServo.class, Config.turret.name);
        turret.setDirection(cfg.SERVO_DIRECTION);
        turret.setPower(0.0);

        encoder = hardwareMap.get(AnalogInput.class, cfg.ENCODER_NAME);
        pid = new PIDFController(kP, kI, kD, 0.0);
        Turret.clearSavedAngleState();
    }

    @Override
    public void init_loop() {
        clearBulkCaches();
        double v = encoder.getVoltage();
        double rawDeg = voltageToServoDeg(v);
        telemetry.addLine("【CR 炮台校正】按 START 開始");
        telemetry.addData("即時電壓 / rawServoDeg", String.format(Locale.US, "%.4f V | %.2f°", v, rawDeg));
        telemetry.addLine("搖桿左右=手動慢轉 | 按住A=PID追蹤 testTargetDeg | X=重置紀錄");
        telemetry.update();
    }

    @Override
    public void start() {
        clearBulkCaches();
        resetTracking();
    }

    @Override
    public void loop() {
        clearBulkCaches();
        TurretConfig cfg = Config.turretConfig;

        if (gamepad1.xWasPressed()) {
            resetTracking();
        }

        double v = encoder.getVoltage();
        if (v < minV) minV = v;
        if (v > maxV) maxV = v;

        double rawServoDeg = voltageToServoDeg(v);
        if (!angleInit) {
            prevRawServoDeg = rawServoDeg;
            unwrappedServoDeg = wrapSigned180(rawServoDeg - cfg.ZERO_SERVO_DEG);
            angleInit = true;
        } else {
            double delta = wrapSigned180(rawServoDeg - prevRawServoDeg);
            unwrappedServoDeg += delta;
            prevRawServoDeg = rawServoDeg;
        }
        double gearRatio = (Math.abs(cfg.GEAR_RATIO) > 1e-6) ? cfg.GEAR_RATIO : 1.0;
        double dir = (cfg.DIRECTION >= 0.0) ? 1.0 : -1.0;
        turretDeg = (dir * unwrappedServoDeg) / gearRatio;

        double cmdPower;
        String modeStr;
        if (gamepad1.a) {
            double maxP = Range.clip(Math.abs(cfg.MAX_POWER), 0.0, 1.0);
            pid.setCoefficients(kP, kI, kD, 0.0);
            pid.setOutputRange(-maxP, maxP);
            double clampedTarget = Range.clip(testTargetDeg, cfg.MIN_ANGLE_DEG, cfg.MAX_ANGLE_DEG);
            double err = clampedTarget - turretDeg;
            if (Math.abs(err) <= cfg.ANGLE_TOLERANCE_DEG) {
                cmdPower = 0.0;
                pid.reset();
            } else {
                cmdPower = Range.clip(pid.calculate(clampedTarget, turretDeg) + Math.signum(err) * Math.abs(kS), -maxP, maxP);
            }
            modeStr = String.format(Locale.US, "PID 測試 (目標=%.1f°)", clampedTarget);
        } else {
            pid.reset();
            double stick = -gamepad1.left_stick_x; // 左推 = +（逆時針）
            if (Math.abs(stick) < 0.06) {
                stick = 0.0;
            }
            cmdPower = Range.clip(stick * Math.abs(manualMaxPower), -0.6, 0.6);
            modeStr = "手動慢轉（左搖桿左右）";
        }

        // 邊界防扯線保護
        if (turretDeg >= cfg.MAX_ANGLE_DEG && cmdPower > 0.0) {
            cmdPower = 0.0;
        } else if (turretDeg <= cfg.MIN_ANGLE_DEG && cmdPower < 0.0) {
            cmdPower = 0.0;
        }

        turret.setPower(cmdPower);

        telemetry.addData("模式", modeStr);
        telemetry.addData("Analog 電壓", String.format(Locale.US, "now=%.4fV | min=%.4fV | max=%.4fV", v, minV, maxV));
        telemetry.addData("Servo 原始角 (填 ZERO_SERVO_DEG)", String.format(Locale.US, "%.2f°", rawServoDeg));
        telemetry.addData("炮台連續角度", String.format(Locale.US, "%+.2f°（範圍 %.0f° ~ %+.0f°）",
                turretDeg, cfg.MIN_ANGLE_DEG, cfg.MAX_ANGLE_DEG));
        telemetry.addData("輸出功率", String.format(Locale.US, "%+.3f", cmdPower));
        telemetry.addLine("左推搖桿=+功率(應逆時針且角度遞增) | 按住A=PID測試 | X=重置min/max");

        panelsTelemetry.addData("voltage", v);
        panelsTelemetry.addData("minV", minV);
        panelsTelemetry.addData("maxV", maxV);
        panelsTelemetry.addData("rawServoDeg", rawServoDeg);
        panelsTelemetry.addData("turretDeg", turretDeg);
        panelsTelemetry.addData("testTargetDeg", testTargetDeg);
        panelsTelemetry.addData("cmdPower", cmdPower);

        telemetry.update();
        panelsTelemetry.update();
    }

    @Override
    public void stop() {
        if (turret != null) {
            turret.setPower(0.0);
        }
    }

    private void resetTracking() {
        minV = 5.0;
        maxV = 0.0;
        angleInit = false;
        pid.reset();
    }

    private void clearBulkCaches() {
        for (LynxModule hub : lynxModules) {
            hub.clearBulkCache();
        }
    }

    private double voltageToServoDeg(double v) {
        TurretConfig cfg = Config.turretConfig;
        double span = Math.max(0.1, cfg.ANALOG_MAX_VOLTAGE - cfg.ANALOG_MIN_VOLTAGE);
        double norm = Range.clip((v - cfg.ANALOG_MIN_VOLTAGE) / span, 0.0, 1.0);
        return norm * 360.0;
    }

    private static double wrapSigned180(double deg) {
        return ((deg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }
}
