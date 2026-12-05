package org.firstinspires.ftc.teamcode.pedro.swerve;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.revhub.drivetrains.CoaxialPodConfig;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.SwerveConstants;

import java.util.List;
import java.util.Locale;

/**
 * 【Pedro Swerve 調適步驟 1】自動尋找類比零點、來回擺動量測 Analog Min/Max 與伺服方向確認
 *
 * 自動流程（按 START 後四輪平行執行，建議先架空車體）：
 * 1. WARMUP      : 短暫等待編碼器電壓穩定。
 * 2. DETECT_DIR  : 慢轉偵測正功率是否使類比電壓遞增（同步檢查 servoDirection）。
 * 3. SEEK_ZERO   : 沿最短路徑轉向各組類比編碼器的零點（0V / MaxV 跨界點），接近時自動減速。
 * 4. MOVE_EDGE   : 到達零點後微移至擺動區間起點，並清空量測值準備精準採樣。
 * 5. OSCILLATE   : 在零點兩側自動慢速來回跨界擺動 n 次（共 2n 次跨界），記錄精準的 analogMin / analogMax。
 * 6. RETURN_ZERO : 完成 n 次來回後轉回零點附近停下。
 * 7. DONE        : 停止全部伺服並輸出各輪最終 analogMin、analogMax 與 servoDirection 檢查結果。
 *
 * 手把操作：
 *   方向鍵 上/下 : 調整來回次數 n（可在 init 或完成後調整）
 *   X           : 重新開始自動量測
 *   B           : 緊急停止全部伺服
 */
@Configurable
@TeleOp(name = "1. 編碼器最大/小值調適", group = "SwerveTuner")
public class AnalogMinMaxTuner extends OpMode {
    // 可透過 Panels 即時調整的參數
    public static int oscillateCount = 100;           // 在零點附近來回轉動的次數 n（1 次來回 = 雙向各跨零點 1 次）
    public static double searchPower = 0.28;        // 尋找零點時的旋轉功率
    public static double oscillatePower = 0.18;     // 在零點附近來回慢轉量測的功率
    public static double swingVoltage = 0.35;       // 在零點兩側各擺動多少伏特（約 ±40°）
    public static double phaseTimeoutSec = 8.0;     // 單一階段逾時保護（秒）

    private static final double WARMUP_SEC = 0.12;
    private static final double DEFAULT_MIN_V = 0.0;
    private static final double DEFAULT_MAX_V = 3.2;
    private static final double WRAP_JUMP_THRESHOLD = 1.4;
    private static final double NORMAL_STEP_MIN_V = 0.005;
    private static final double NORMAL_STEP_MAX_V = 0.45;
    private static final double DIR_DETECT_DELTA_V = 0.15;
    private static final double ZONE_MARGIN_V = 0.35;
    private static final double SLOWDOWN_BAND_V = 0.55;
    private static final double ZERO_TOLERANCE_V = 0.08;

    private enum PodState {
        WARMUP("預熱"),
        DETECT_DIR("偵測方向"),
        SEEK_ZERO("尋找零點"),
        MOVE_TO_EDGE("就位起點"),
        OSCILLATE("零點擺動"),
        RETURN_ZERO("回到零點"),
        DONE("完成"),
        TIMEOUT("逾時停止"),
        STOPPED("手動停止");

        final String displayName;

        PodState(String displayName) {
            this.displayName = displayName;
        }
    }

    private final CoaxialPodConfig[] configs = {
            SwerveConstants.leftFront,
            SwerveConstants.rightFront,
            SwerveConstants.leftBack,
            SwerveConstants.rightBack
    };
    private final String[] labels = {"LF", "RF", "LB", "RB"};
    private final PodTuner[] tuners = new PodTuner[4];

    private List<LynxModule> lynxModules;
    private TelemetryManager panelsTelemetry;
    private boolean manualStopped = false;

    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        lynxModules = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : lynxModules) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        for (int i = 0; i < 4; i++) {
            CRServo servo = hardwareMap.get(CRServo.class, configs[i].servoName.get());
            servo.setDirection(configs[i].servoDirection.get());
            // 喚醒 Servo Hub 供電與 PWM，讓 Axon 類比編碼器立刻輸出訊號
            servo.setPower(0.0);

            AnalogInput encoder = hardwareMap.get(AnalogInput.class, configs[i].servoEncoderName.get());
            tuners[i] = new PodTuner(labels[i], servo, encoder);
        }
    }

    @Override
    public void init_loop() {
        clearBulkCaches();
        handleCountAdjust();

        int targetN = getClampedOscillateCount();
        telemetry.addLine("【步驟 1】按 START 自動找各輪零點並來回擺動量測 Analog Min/Max（建議架空車體）");
        telemetry.addData("來回次數 n", targetN + " 次（方向鍵 上/下 可調整）");
        telemetry.addLine("執行中操作：按 X = 重新量測｜按 B = 緊急停止");
        for (int i = 0; i < 4; i++) {
            telemetry.addData(labels[i] + " 即時電壓",
                    String.format(Locale.US, "%.3f V", tuners[i].encoder.getVoltage()));
        }
        telemetry.update();
    }

    @Override
    public void start() {
        restartCalibration();
    }

    @Override
    public void loop() {
        clearBulkCaches();

        if (gamepad1.bWasPressed()) {
            manualStopped = true;
            for (PodTuner tuner : tuners) {
                tuner.emergencyStop();
            }
        }
        if (gamepad1.xWasPressed()) {
            restartCalibration();
        }

        boolean allFinished = true;
        boolean allSucceeded = true;
        for (PodTuner tuner : tuners) {
            if (!tuner.isFinished()) {
                allFinished = false;
            }
            if (tuner.state != PodState.DONE) {
                allSucceeded = false;
            }
        }

        if (allFinished) {
            handleCountAdjust();
        }

        if (!manualStopped) {
            for (PodTuner tuner : tuners) {
                tuner.update();
            }
        }

        // 重新確認更新後的完成狀態
        allFinished = true;
        allSucceeded = true;
        for (PodTuner tuner : tuners) {
            if (!tuner.isFinished()) {
                allFinished = false;
            }
            if (tuner.state != PodState.DONE) {
                allSucceeded = false;
            }
        }

        if (manualStopped) {
            telemetry.addLine("【已手動停止】按 X 重新開始自動量測｜方向鍵 上/下 調整次數 n=" + getClampedOscillateCount());
        } else if (allSucceeded) {
            telemetry.addLine("【量測完成】全部 4 輪已完成零點來回量測，請將下列數值填入 SwerveConstants.java");
            telemetry.addLine("按 X 可重新量測｜方向鍵 上/下 可調整次數 n=" + getClampedOscillateCount());
        } else if (allFinished) {
            telemetry.addLine("【部分輪組逾時停止】請檢查標示逾時的伺服或編碼器連線，按 X 可重試");
        } else {
            telemetry.addLine(String.format(Locale.US,
                    "【自動量測中】目標：找零點並來回擺動 %d 次（按 B 緊急停止｜按 X 重置）",
                    tuners[0].targetCycles));
        }

        for (PodTuner tuner : tuners) {
            String minStr = tuner.hasMeasuredMinMax()
                    ? String.format(Locale.US, "%.4f", tuner.minVoltage)
                    : "--";
            String maxStr = tuner.hasMeasuredMinMax()
                    ? String.format(Locale.US, "%.4f", tuner.maxVoltage)
                    : "--";

            String summary = String.format(Locale.US,
                    "[%s] now=%.3fV | min=%s | max=%s | 來回=%d/%d | %s",
                    tuner.state.displayName,
                    tuner.lastVoltage,
                    minStr,
                    maxStr,
                    tuner.getCompletedCycles(),
                    tuner.targetCycles,
                    tuner.getDirHint());
            telemetry.addData(tuner.label, summary);

            panelsTelemetry.addData(tuner.label + "_state", tuner.state.name());
            panelsTelemetry.addData(tuner.label + "_nowV", tuner.lastVoltage);
            panelsTelemetry.addData(tuner.label + "_minV", tuner.hasMeasuredMinMax() ? tuner.minVoltage : -1.0);
            panelsTelemetry.addData(tuner.label + "_maxV", tuner.hasMeasuredMinMax() ? tuner.maxVoltage : -1.0);
            panelsTelemetry.addData(tuner.label + "_analogMin", tuner.hasMeasuredMinMax() ? tuner.minVoltage : -1.0);
            panelsTelemetry.addData(tuner.label + "_analogMax", tuner.hasMeasuredMinMax() ? tuner.maxVoltage : -1.0);
            panelsTelemetry.addData(tuner.label + "_cycles", tuner.getCompletedCycles());
            panelsTelemetry.addData(tuner.label + "_wraps", tuner.wrapCount);
            panelsTelemetry.addData(tuner.label + "_servoDir", tuner.getDirHint());
        }

        if (allFinished && !manualStopped) {
            telemetry.addLine("--- SwerveConstants.java 輸出結果 ---");
            for (PodTuner tuner : tuners) {
                if (tuner.hasMeasuredMinMax()) {
                    telemetry.addData(tuner.label + " 結果", String.format(Locale.US,
                            "analogMin=%.4f, analogMax=%.4f (%s)",
                            tuner.minVoltage, tuner.maxVoltage, tuner.getDirHint()));
                } else {
                    telemetry.addData(tuner.label + " 結果", "量測未完成 (" + tuner.state.displayName + ")");
                }
            }
        }

        panelsTelemetry.addData("allDone", allSucceeded);
        telemetry.update();
        panelsTelemetry.update();
    }

    @Override
    public void stop() {
        for (PodTuner tuner : tuners) {
            if (tuner != null && tuner.servo != null) {
                tuner.servo.setPower(0.0);
            }
        }
    }

    private void restartCalibration() {
        manualStopped = false;
        int targetN = getClampedOscillateCount();
        for (PodTuner tuner : tuners) {
            tuner.reset(targetN);
        }
    }

    private void handleCountAdjust() {
        if (gamepad1.dpadUpWasPressed()) {
            oscillateCount = Math.min(20, getClampedOscillateCount() + 1);
        } else if (gamepad1.dpadDownWasPressed()) {
            oscillateCount = Math.max(1, getClampedOscillateCount() - 1);
        }
    }

    private void clearBulkCaches() {
        for (LynxModule hub : lynxModules) {
            hub.clearBulkCache();
        }
    }

    private static int getClampedOscillateCount() {
        return Math.max(1, oscillateCount);
    }

    private static double getClampedSwingV() {
        return Math.max(0.15, Math.min(0.80, Math.abs(swingVoltage)));
    }

    private static double getClampedPower(double p) {
        return Math.max(0.08, Math.min(0.50, Math.abs(p)));
    }

    private static class PodTuner {
        final String label;
        final CRServo servo;
        final AnalogInput encoder;
        final ElapsedTime phaseTimer = new ElapsedTime();

        PodState state = PodState.WARMUP;
        int targetCycles = 5;

        double lastVoltage = 0.0;
        double prevVoltage = Double.NaN;
        double approxMinV = Double.POSITIVE_INFINITY;
        double approxMaxV = Double.NEGATIVE_INFINITY;

        // 擺動階段精準量測出的 analogMin / analogMax
        double minVoltage = Double.POSITIVE_INFINITY;
        double maxVoltage = Double.NEGATIVE_INFINITY;

        // 方向偵測：+1 表示正功率使電壓遞增（方向正確），-1 表示需反轉 servoDirection
        double posMoveAccum = 0.0;
        double negMoveAccum = 0.0;
        int dirSign = 0;

        // 尋找零點與擺動狀態變數
        int seekVoltageDir = 1;       // +1: 朝電壓遞增方向找零點；-1: 朝電壓遞減方向找零點
        boolean startOnLowSide = true;
        int oscVoltageDir = 1;        // +1: 電壓遞增跨界 (高->低)；-1: 電壓遞減跨界 (低->高)
        boolean wasOnStartSide = false;
        boolean passedWrap = false;
        int completedHalfCycles = 0;
        int wrapCount = 0;
        int returnVoltageDir = 1;

        PodTuner(String label, CRServo servo, AnalogInput encoder) {
            this.label = label;
            this.servo = servo;
            this.encoder = encoder;
        }

        void reset(int cycles) {
            targetCycles = Math.max(1, cycles);
            state = PodState.WARMUP;
            prevVoltage = Double.NaN;
            approxMinV = Double.POSITIVE_INFINITY;
            approxMaxV = Double.NEGATIVE_INFINITY;
            minVoltage = Double.POSITIVE_INFINITY;
            maxVoltage = Double.NEGATIVE_INFINITY;
            posMoveAccum = 0.0;
            negMoveAccum = 0.0;
            dirSign = 0;
            seekVoltageDir = 1;
            startOnLowSide = true;
            oscVoltageDir = 1;
            wasOnStartSide = false;
            passedWrap = false;
            completedHalfCycles = 0;
            wrapCount = 0;
            returnVoltageDir = 1;
            servo.setPower(0.0);
            phaseTimer.reset();
        }

        void emergencyStop() {
            servo.setPower(0.0);
            state = PodState.STOPPED;
        }

        boolean isFinished() {
            return state == PodState.DONE || state == PodState.TIMEOUT || state == PodState.STOPPED;
        }

        boolean hasMeasuredMinMax() {
            return Double.isFinite(minVoltage) && Double.isFinite(maxVoltage) && minVoltage <= maxVoltage;
        }

        int getCompletedCycles() {
            return completedHalfCycles / 2;
        }

        String getDirHint() {
            if (dirSign == 0) {
                return "偵測中";
            }
            return dirSign > 0 ? "方向OK" : "請反轉servoDirection!";
        }

        void update() {
            double v = encoder.getVoltage();
            lastVoltage = v;

            if (isFinished()) {
                servo.setPower(0.0);
                return;
            }

            if (state != PodState.WARMUP && phaseTimer.seconds() > Math.max(2.0, phaseTimeoutSec)) {
                servo.setPower(0.0);
                state = PodState.TIMEOUT;
                return;
            }

            // 持續估計編碼器的上下邊界供轉向門檻計算（不污染正式量測的 minVoltage/maxVoltage）
            if (v < 1.0 && v < approxMinV) {
                approxMinV = v;
            }
            if (v > 2.2 && v > approxMaxV) {
                approxMaxV = v;
            }

            double effMin = (approxMinV < 1.0) ? approxMinV : DEFAULT_MIN_V;
            double effMax = (approxMaxV > 2.2) ? approxMaxV : DEFAULT_MAX_V;
            double midV = 0.5 * (effMin + effMax);
            double swingV = getClampedSwingV();
            double lowTarget = effMin + swingV;
            double highTarget = effMax - swingV;
            double pSearch = getClampedPower(searchPower);
            double pOsc = getClampedPower(oscillatePower);

            switch (state) {
                case WARMUP:
                    servo.setPower(0.0);
                    if (phaseTimer.seconds() >= WARMUP_SEC) {
                        prevVoltage = v;
                        transitionTo(PodState.DETECT_DIR);
                    }
                    break;

                case DETECT_DIR:
                    servo.setPower(pSearch);
                    if (!Double.isNaN(prevVoltage)) {
                        double dv = v - prevVoltage;
                        if (Math.abs(dv) > WRAP_JUMP_THRESHOLD) {
                            // 偵測方向途中剛好跨過零點：由跳變方向即可確定 dirSign，且已到達零點
                            if (dv < -WRAP_JUMP_THRESHOLD) {
                                dirSign = 1;
                                if (prevVoltage > 2.2 && prevVoltage > approxMaxV) approxMaxV = prevVoltage;
                                if (v < 1.0 && v < approxMinV) approxMinV = v;
                                startOnLowSide = true;
                            } else {
                                dirSign = -1;
                                if (prevVoltage < 1.0 && prevVoltage < approxMinV) approxMinV = prevVoltage;
                                if (v > 2.2 && v > approxMaxV) approxMaxV = v;
                                startOnLowSide = false;
                            }
                            transitionTo(PodState.MOVE_TO_EDGE);
                            break;
                        } else if (Math.abs(dv) > NORMAL_STEP_MIN_V && Math.abs(dv) < NORMAL_STEP_MAX_V) {
                            // 僅以平滑小步變動累積方向，排除跨界過渡雜訊
                            if (dv > 0) posMoveAccum += dv;
                            else negMoveAccum += (-dv);
                        }
                    }

                    if (Math.abs(posMoveAccum - negMoveAccum) >= DIR_DETECT_DELTA_V) {
                        dirSign = (posMoveAccum >= negMoveAccum) ? 1 : -1;
                        // 選擇離 0V/MaxV 跨界點較近的方向前往零點
                        seekVoltageDir = (v >= midV) ? 1 : -1;
                        transitionTo(PodState.SEEK_ZERO);
                    }
                    break;

                case SEEK_ZERO: {
                    boolean nearBoundary = (seekVoltageDir > 0 && v > effMax - SLOWDOWN_BAND_V)
                            || (seekVoltageDir < 0 && v < effMin + SLOWDOWN_BAND_V);
                    double speed = nearBoundary ? pOsc : pSearch;
                    servo.setPower(seekVoltageDir * dirSign * speed);

                    if (seekVoltageDir > 0 && v < midV - ZONE_MARGIN_V) {
                        // 朝高電壓轉並成功跨過零點到達低電壓側
                        startOnLowSide = true;
                        transitionTo(PodState.MOVE_TO_EDGE);
                    } else if (seekVoltageDir < 0 && v > midV + ZONE_MARGIN_V) {
                        // 朝低電壓轉並成功跨過零點到達高電壓側
                        startOnLowSide = false;
                        transitionTo(PodState.MOVE_TO_EDGE);
                    }
                    break;
                }

                case MOVE_TO_EDGE:
                    if (startOnLowSide) {
                        // 在低電壓側微調至 +swingVoltage 處，再開始反轉跨零點
                        if (v < midV && v >= lowTarget) {
                            beginOscillation(-1);
                        } else {
                            servo.setPower(dirSign * pOsc);
                        }
                    } else {
                        // 在高電壓側微調至 max - swingVoltage 處，再開始反轉跨零點
                        if (v > midV && v <= highTarget) {
                            beginOscillation(1);
                        } else {
                            servo.setPower(-dirSign * pOsc);
                        }
                    }
                    break;

                case OSCILLATE:
                    // 記錄零點來回擺動過程中的真實最小與最大電壓
                    if (v < minVoltage) minVoltage = v;
                    if (v > maxVoltage) maxVoltage = v;

                    servo.setPower(oscVoltageDir * dirSign * pOsc);

                    if (oscVoltageDir > 0) {
                        // 朝電壓遞增方向擺動：高電壓側 -> 跨零點 -> 低電壓側 lowTarget
                        if (!passedWrap) {
                            if (v > midV + ZONE_MARGIN_V) {
                                wasOnStartSide = true;
                            }
                            if (wasOnStartSide && v < midV - ZONE_MARGIN_V) {
                                passedWrap = true;
                                wrapCount++;
                                phaseTimer.reset();
                            }
                        } else if (v < midV && v >= lowTarget) {
                            completedHalfCycles++;
                            if (completedHalfCycles >= targetCycles * 2) {
                                beginReturnToZero(v, midV);
                            } else {
                                oscVoltageDir = -1;
                                wasOnStartSide = true;
                                passedWrap = false;
                                phaseTimer.reset();
                            }
                        }
                    } else {
                        // 朝電壓遞減方向擺動：低電壓側 -> 跨零點 -> 高電壓側 highTarget
                        if (!passedWrap) {
                            if (v < midV - ZONE_MARGIN_V) {
                                wasOnStartSide = true;
                            }
                            if (wasOnStartSide && v > midV + ZONE_MARGIN_V) {
                                passedWrap = true;
                                wrapCount++;
                                phaseTimer.reset();
                            }
                        } else if (v > midV && v <= highTarget) {
                            completedHalfCycles++;
                            if (completedHalfCycles >= targetCycles * 2) {
                                beginReturnToZero(v, midV);
                            } else {
                                oscVoltageDir = 1;
                                wasOnStartSide = true;
                                passedWrap = false;
                                phaseTimer.reset();
                            }
                        }
                    }
                    break;

                case RETURN_ZERO:
                    if (v < minVoltage) minVoltage = v;
                    if (v > maxVoltage) maxVoltage = v;

                    if (returnVoltageDir < 0) {
                        if (v <= effMin + ZERO_TOLERANCE_V || v > midV + ZONE_MARGIN_V) {
                            servo.setPower(0.0);
                            transitionTo(PodState.DONE);
                        } else {
                            servo.setPower(-dirSign * pOsc);
                        }
                    } else {
                        if (v >= effMax - ZERO_TOLERANCE_V || v < midV - ZONE_MARGIN_V) {
                            servo.setPower(0.0);
                            transitionTo(PodState.DONE);
                        } else {
                            servo.setPower(dirSign * pOsc);
                        }
                    }
                    break;

                default:
                    servo.setPower(0.0);
                    break;
            }

            prevVoltage = v;
        }

        private void beginOscillation(int firstOscVoltageDir) {
            minVoltage = Double.POSITIVE_INFINITY;
            maxVoltage = Double.NEGATIVE_INFINITY;
            oscVoltageDir = firstOscVoltageDir;
            wasOnStartSide = true;
            passedWrap = false;
            completedHalfCycles = 0;
            wrapCount = 0;
            transitionTo(PodState.OSCILLATE);
        }

        private void beginReturnToZero(double currentV, double midV) {
            returnVoltageDir = (currentV < midV) ? -1 : 1;
            transitionTo(PodState.RETURN_ZERO);
        }

        private void transitionTo(PodState nextState) {
            state = nextState;
            phaseTimer.reset();
        }
    }
}
