package org.firstinspires.ftc.teamcode.pedro.swerve;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.revhub.drivetrains.CoaxialPodConfig;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.pedro.SwerveConstants;

import java.util.List;
import java.util.Locale;

/**
 * 【Pedro Swerve 調適步驟 1】類比編碼器 Min/Max 電壓與轉向伺服方向確認
 *
 * 功能：
 * 1. init() 自動呼叫 4 顆 CRServo.setPower(0)，確保 REV Servo Hub 立刻供電喚醒 Axon 編碼器。
 * 2. 可用手慢轉輪子，或「按住 RB」自動慢速旋轉 4 顆輪子（放開即停）。
 * 3. 即時顯示 now / min / max 電壓、跨界圈數（wraps >= 2 才算完整量測）。
 * 4. 按住 RB 自動旋轉時，同步驗證「正轉功率是否讓電壓遞增」（Pedro CoaxialPod 要求正功率必須使 rawAngle 遞增），
 *    直接提示每顆 Pod 的 servoDirection 是否正確或需反轉。
 * 5. 按 X 鍵可隨時重置 min / max 與圈數紀錄。
 */
@TeleOp(name = "1. Swerve Analog Min/Max & ServoDir", group = "Pedro Swerve")
public class AnalogMinMaxTuner extends OpMode {
    private static final double AUTO_SPIN_POWER = 0.30;

    private final CoaxialPodConfig[] configs = {
            SwerveConstants.leftFront,
            SwerveConstants.rightFront,
            SwerveConstants.leftBack,
            SwerveConstants.rightBack
    };
    private final String[] labels = {"LF", "RF", "LB", "RB"};

    private final CRServo[] servos = new CRServo[4];
    private final AnalogInput[] encoders = new AnalogInput[4];
    private final double[] minVoltages = new double[4];
    private final double[] maxVoltages = new double[4];
    private final double[] prevVoltages = new double[4];
    private final int[] wrapCounts = new int[4];
    private final double[] posMoveAccum = new double[4];
    private final double[] negMoveAccum = new double[4];

    private List<LynxModule> lynxModules;
    private TelemetryManager panelsTelemetry;

    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        lynxModules = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : lynxModules) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        for (int i = 0; i < 4; i++) {
            servos[i] = hardwareMap.get(CRServo.class, configs[i].servoName.get());
            servos[i].setDirection(configs[i].servoDirection.get());
            // 喚醒 Servo Hub 供電與 PWM，讓 Axon 類比編碼器立刻輸出訊號
            servos[i].setPower(0.0);

            encoders[i] = hardwareMap.get(AnalogInput.class, configs[i].servoEncoderName.get());
        }
        resetStats();
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : lynxModules) {
            hub.clearBulkCache();
        }
        telemetry.addLine("【步驟 1】按 START 開始量測 Min/Max 電壓與伺服方向（建議架空車體）");
        telemetry.addLine("操作：按住 RB = 四輪慢速自轉｜放開 RB = 手動轉輪｜按 X = 重置紀錄");
        for (int i = 0; i < 4; i++) {
            telemetry.addData(labels[i] + " 即時電壓", String.format(Locale.US, "%.3f V", encoders[i].getVoltage()));
        }
        telemetry.update();
    }

    @Override
    public void start() {
        resetStats();
    }

    @Override
    public void loop() {
        for (LynxModule hub : lynxModules) {
            hub.clearBulkCache();
        }

        if (gamepad1.xWasPressed()) {
            resetStats();
        }

        boolean autoSpin = gamepad1.right_bumper;
        double cmdPower = autoSpin ? AUTO_SPIN_POWER : 0.0;

        telemetry.addLine(autoSpin
                ? "【自轉量測中】按住 RB 慢轉中，請至少轉滿 wraps >= 3（按 X 重置）"
                : "【待機／手轉】按住 RB 四輪自轉，或手轉各輪 2~3 圈（按 X 重置）");

        for (int i = 0; i < 4; i++) {
            servos[i].setPower(cmdPower);

            double v = encoders[i].getVoltage();
            if (v < minVoltages[i]) minVoltages[i] = v;
            if (v > maxVoltages[i]) maxVoltages[i] = v;

            if (!Double.isNaN(prevVoltages[i])) {
                double dv = v - prevVoltages[i];
                if (Math.abs(dv) > 1.4) {
                    wrapCounts[i]++;
                } else if (autoSpin && Math.abs(dv) > 0.005) {
                    // 僅在無跨界的正常移動時統計方向（正功率必須使電壓遞增）
                    if (dv > 0) posMoveAccum[i] += dv;
                    else negMoveAccum[i] += (-dv);
                }
            }
            prevVoltages[i] = v;

            String dirHint;
            if (posMoveAccum[i] + negMoveAccum[i] < 0.25) {
                dirHint = "按住RB檢測";
            } else if (posMoveAccum[i] > negMoveAccum[i]) {
                dirHint = "方向OK";
            } else {
                dirHint = "請反轉servoDirection!";
            }

            String summary = String.format(Locale.US,
                    "now=%.3fV | min=%.3f | max=%.3f | wraps=%d | %s",
                    v, minVoltages[i], maxVoltages[i], wrapCounts[i], dirHint);
            telemetry.addData(labels[i], summary);

            panelsTelemetry.addData(labels[i] + "_nowV", v);
            panelsTelemetry.addData(labels[i] + "_minV", minVoltages[i]);
            panelsTelemetry.addData(labels[i] + "_maxV", maxVoltages[i]);
            panelsTelemetry.addData(labels[i] + "_wraps", wrapCounts[i]);
            panelsTelemetry.addData(labels[i] + "_servoDir", dirHint);
        }

        telemetry.addLine("完成後將 min/max 填入 Constants.java 的 analogMinVoltage / analogMaxVoltage");
        telemetry.update();
        panelsTelemetry.update();
    }

    @Override
    public void stop() {
        for (int i = 0; i < 4; i++) {
            if (servos[i] != null) {
                servos[i].setPower(0.0);
            }
        }
    }

    private void resetStats() {
        for (int i = 0; i < 4; i++) {
            minVoltages[i] = 5.0;
            maxVoltages[i] = 0.0;
            prevVoltages[i] = Double.NaN;
            wrapCounts[i] = 0;
            posMoveAccum[i] = 0.0;
            negMoveAccum[i] = 0.0;
        }
    }
}
