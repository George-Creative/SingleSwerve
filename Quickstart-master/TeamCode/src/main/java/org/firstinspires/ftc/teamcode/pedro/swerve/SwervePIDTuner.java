package org.firstinspires.ftc.teamcode.pedro.swerve;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.controllers.Controller;
import com.pedropathing.revhub.drivetrains.CoaxialPod;
import com.pedropathing.revhub.drivetrains.CoaxialPodConfig;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.SwerveConstants;

import java.util.List;
import java.util.Locale;

/**
 * 【Pedro Swerve 調適步驟 3】轉向 PIDF 調參（支援 Panels 即時調參與波形圖）
 *
 * 修正原版 SwervePIDTuner 的重大問題：
 * 1. 原版每個 loop() 都重新 new Controller，導致微分項 D 與積分項 I 狀態每幀被清空完全失效；
 *    本版僅在 kP/kI/kD/kF 數值改變時才重建 Controller，確保 D 項阻尼真實生效。
 * 2. 支援透過 Panels 或手把 LB/RB 即時切換測試哪顆 Pod（LF / RF / LB / RB / 全部 4 輪），無須重編程式。
 * 3. 使用 0° <-> +75° 階躍（避開 Pedro CoaxialPod >90° 自動翻轉 180° 邊界），
 *    並自動計算上升時間 t90、超調量 Overshoot、收斂時間 Settle(±3°)。
 *
 * 建議在「輪子落地實載」狀態下調參（架空調好的參數落地通常會偏軟）。
 *
 * 手把操作：
 *   LB / RB  : 切換目標 Pod（LF -> RF -> LB -> RB -> ALL）
 *   A        : 觸發單次階躍（0° <-> +75°）並量測性能指標
 *   B        : 開關自動方波（每隔 oscillatePeriodSec 自動來回 0° <-> +75° 方便看 Panels 曲線）
 *   方向鍵    : 手動指向 上=0° / 左=+60° / 右=-60° / 下=180°
 *   X        : 暫停／恢復伺服輸出
 */
@Configurable
@TeleOp(name = "3. SwervePID調適", group = "SwerveTuner")
public class SwervePIDTuner extends OpMode {
    public static int podIndex = 0;            // 0=LF, 1=RF, 2=LB, 3=RB, 4=ALL
    public static double kP = 0.30;
    public static double kI = 0.0;
    public static double kD = 0.0086;
    public static double kF = 0.015;
    public static boolean perPodPidf = false;  // true = 4 輪各自使用獨立 PIDF（供 PC 自動調參插件同步調適）
    public static double lf_kP = 0.0, lf_kI = 0.0, lf_kD = 0.0, lf_kF = 0.0;
    public static double rf_kP = 0.0, rf_kI = 0.0, rf_kD = 0.0, rf_kF = 0.0;
    public static double lb_kP = 0.0, lb_kI = 0.0, lb_kD = 0.0, lb_kF = 0.0;
    public static double rb_kP = 0.0, rb_kI = 0.0, rb_kD = 0.0, rb_kF = 0.0;
    public static double targetDeg = 0.0;      // 車體座標角度：0°=前, +90°=左, -90°=右
    public static double stepAngleDeg = 75.0;  // 預設 75° 避開 90° 翻轉邊界
    public static boolean autoOscillate = false;
    public static double oscillatePeriodSec = 1.6;
    public static boolean outputEnabled = true; // 供手把 X 鍵或 PC 插件即時啟停輸出
    public static boolean openLoopTest = false; // 供 PC 插件開迴路爬坡量測靜摩擦 kF
    public static double openLoopPower = 0.0;

    private final CoaxialPodConfig[] configs = {
            SwerveConstants.leftFront,
            SwerveConstants.rightFront,
            SwerveConstants.leftBack,
            SwerveConstants.rightBack
    };
    private final String[] labels = {"LF", "RF", "LB", "RB", "ALL"};
    private final CoaxialPod[] pods = new CoaxialPod[4];

    private List<LynxModule> lynxModules;
    private TelemetryManager panelsTelemetry;

    private final double[] lastP = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private final double[] lastI = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private final double[] lastD = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private final double[] lastF = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private boolean stepHigh = false;

    // 階躍響應指標追蹤
    private final ElapsedTime oscTimer = new ElapsedTime();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private double stepStartDeg = 0.0;
    private double stepCommandDeg = 0.0;
    private double riseTime90 = -1.0;
    private double maxOvershootDeg = 0.0;
    private double settleTimeSec = 0.0;
    private boolean trackingStep = false;

    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        lynxModules = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : lynxModules) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        for (int i = 0; i < 4; i++) {
            pods[i] = new CoaxialPod(hardwareMap, configs[i]);
            pods[i].setMotorToFloat();
            pods[i].setServoPower(0.0);
            pods[i].setMotorPower(0.0);
        }
        applyControllerIfChanged();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("【步驟 3】轉向 PIDF 調參（建議落地實載調參，搭配 Panels 波形圖）");
        telemetry.addLine("手把：LB/RB 換輪｜A 階躍測試｜B 自動方波｜X 暫停輸出");
        telemetry.update();
    }

    @Override
    public void start() {
        oscTimer.reset();
        stepTimer.reset();
        openLoopTest = false;
        openLoopPower = 0.0;
        outputEnabled = true;
    }

    @Override
    public void loop() {
        for (LynxModule hub : lynxModules) {
            hub.clearBulkCache();
        }

        // 手把控制
        if (gamepad1.leftBumperWasPressed()) {
            podIndex = (podIndex + 4) % 5;
        }
        if (gamepad1.rightBumperWasPressed()) {
            podIndex = (podIndex + 1) % 5;
        }
        if (gamepad1.xWasPressed()) {
            outputEnabled = !outputEnabled;
        }
        if (gamepad1.bWasPressed()) {
            autoOscillate = !autoOscillate;
            oscTimer.reset();
        }
        if (gamepad1.aWasPressed()) {
            autoOscillate = false;
            triggerStepToggle();
        }
        if (gamepad1.dpadUpWasPressed()) {
            autoOscillate = false;
            startStepTo(0.0);
        } else if (gamepad1.dpadLeftWasPressed()) {
            autoOscillate = false;
            startStepTo(60.0);
        } else if (gamepad1.dpadRightWasPressed()) {
            autoOscillate = false;
            startStepTo(-60.0);
        } else if (gamepad1.dpadDownWasPressed()) {
            autoOscillate = false;
            startStepTo(180.0);
        }

        if (autoOscillate && oscTimer.seconds() >= Math.max(0.5, oscillatePeriodSec)) {
            oscTimer.reset();
            triggerStepToggle();
        }

        // 僅在參數變動時更新 Controller，保留 D/I 內部狀態
        applyControllerIfChanged();

        int safeIdx = Math.max(0, Math.min(4, podIndex));
        int focusIdx = (safeIdx == 4) ? 0 : safeIdx;
        double wheelThetaRad = Angle.normalize(Math.PI / 2.0 + Math.toRadians(targetDeg));

        for (int i = 0; i < 4; i++) {
            boolean active = outputEnabled && (safeIdx == 4 || safeIdx == i);
            if (!active) {
                pods[i].setServoPower(0.0);
                pods[i].setMotorPower(0.0);
            } else if (openLoopTest) {
                double pwr = Math.max(-0.5, Math.min(0.5, openLoopPower));
                pods[i].setMotorPower(0.0);
                pods[i].setServoPower(pwr);
            } else {
                pods[i].move(wheelThetaRad, 0.0, false);
            }
        }

        double currentDeg = getBodyDeg(focusIdx);
        double axisErrDeg = normAxisErrDeg(targetDeg - currentDeg);

        // 更新階躍響應指標
        if (trackingStep) {
            double t = stepTimer.seconds();
            double totalStep = normAxisErrDeg(stepCommandDeg - stepStartDeg);
            double absStep = Math.abs(totalStep);
            if (absStep > 10.0) {
                double progress = absStep - Math.signum(totalStep) * axisErrDeg;
                if (riseTime90 < 0 && progress >= 0.90 * absStep) {
                    riseTime90 = t;
                }
                double overshoot = progress - absStep;
                if (overshoot > maxOvershootDeg) {
                    maxOvershootDeg = overshoot;
                }
                if (Math.abs(axisErrDeg) > 3.0) {
                    settleTimeSec = t;
                }
            }
        }

        telemetry.addData("目標 Pod / 輸出", labels[safeIdx] + " | " + (outputEnabled ? "啟用" : "已暫停(按X恢復)")
                + (autoOscillate ? " | 自動方波中" : ""));
        if (perPodPidf) {
            telemetry.addData("PIDF(獨立)", String.format(Locale.US,
                    "LF(%.3f,%.4f,%.3f) RF(%.3f,%.4f,%.3f)", lf_kP, lf_kD, lf_kF, rf_kP, rf_kD, rf_kF));
            telemetry.addData("PIDF(獨立2)", String.format(Locale.US,
                    "LB(%.3f,%.4f,%.3f) RB(%.3f,%.4f,%.3f)", lb_kP, lb_kD, lb_kF, rb_kP, rb_kD, rb_kF));
        } else {
            telemetry.addData("PIDF", String.format(Locale.US, "P=%.3f  I=%.4f  D=%.4f  F=%.4f", kP, kI, kD, kF));
        }
        telemetry.addData("角度追蹤(" + labels[focusIdx] + ")",
                String.format(Locale.US, "目標=%+.1f° | 目前=%+.1f° | 誤差=%+.2f°", targetDeg, currentDeg, axisErrDeg));
        telemetry.addData("階躍指標", String.format(Locale.US,
                "t90=%s | 超調=%.1f° | 收斂(±3°)=%.2fs",
                riseTime90 >= 0 ? String.format(Locale.US, "%.2fs", riseTime90) : "--",
                maxOvershootDeg, settleTimeSec));
        telemetry.addLine("操作：LB/RB換輪 | A階躍 | B自動方波 | X暫停 | Panels可即時改P/D/F");

        panelsTelemetry.addData("podIndex", safeIdx);
        panelsTelemetry.addData("targetDeg", targetDeg);
        panelsTelemetry.addData("currentDeg", currentDeg);
        panelsTelemetry.addData("errorDeg", axisErrDeg);
        panelsTelemetry.addData("riseTime90", riseTime90);
        panelsTelemetry.addData("overshootDeg", maxOvershootDeg);
        panelsTelemetry.addData("settleTimeSec", settleTimeSec);
        panelsTelemetry.addData("lf_deg", getBodyDeg(0));
        panelsTelemetry.addData("rf_deg", getBodyDeg(1));
        panelsTelemetry.addData("lb_deg", getBodyDeg(2));
        panelsTelemetry.addData("rb_deg", getBodyDeg(3));

        telemetry.update();
        panelsTelemetry.update();
    }

    @Override
    public void stop() {
        for (int i = 0; i < 4; i++) {
            if (pods[i] != null) {
                pods[i].setServoPower(0.0);
                pods[i].setMotorPower(0.0);
            }
        }
    }

    private void applyControllerIfChanged() {
        double[] pArr = perPodPidf ? new double[]{lf_kP, rf_kP, lb_kP, rb_kP} : new double[]{kP, kP, kP, kP};
        double[] iArr = perPodPidf ? new double[]{lf_kI, rf_kI, lb_kI, rb_kI} : new double[]{kI, kI, kI, kI};
        double[] dArr = perPodPidf ? new double[]{lf_kD, rf_kD, lb_kD, rb_kD} : new double[]{kD, kD, kD, kD};
        double[] fArr = perPodPidf ? new double[]{lf_kF, rf_kF, lb_kF, rb_kF} : new double[]{kF, kF, kF, kF};

        for (int i = 0; i < 4; i++) {
            if (pArr[i] == lastP[i] && iArr[i] == lastI[i] && dArr[i] == lastD[i] && fArr[i] == lastF[i]) {
                continue;
            }
            lastP[i] = pArr[i];
            lastI[i] = iArr[i];
            lastD[i] = dArr[i];
            lastF[i] = fArr[i];
            configs[i].turnController.set(
                    Controller.pid(pArr[i], iArr[i], dArr[i]).plus(Controller.proportionalFeedforward(fArr[i]))
            );
        }
    }

    private void triggerStepToggle() {
        stepHigh = !stepHigh;
        double safeStep = Math.max(15.0, Math.min(80.0, Math.abs(stepAngleDeg)));
        startStepTo(stepHigh ? safeStep : 0.0);
    }

    private void startStepTo(double nextTargetDeg) {
        int focusIdx = Math.max(0, Math.min(3, podIndex == 4 ? 0 : podIndex));
        stepStartDeg = getBodyDeg(focusIdx);
        stepCommandDeg = nextTargetDeg;
        targetDeg = nextTargetDeg;
        riseTime90 = -1.0;
        maxOvershootDeg = 0.0;
        settleTimeSec = 0.0;
        stepTimer.reset();
        trackingStep = true;
    }

    private double getBodyDeg(int i) {
        boolean encRev = configs[i].encoderReversed.get();
        double actualEncRad = Angle.normalize(pods[i].getAngle());
        double u = Angle.normalize(actualEncRad - Math.PI / 2.0);
        double wheelTheta = encRev ? u : Angle.normalize(2.0 * Math.PI - u);
        return Math.toDegrees(Angle.normalizeSigned(wheelTheta - Math.PI / 2.0));
    }

    private static double normAxisErrDeg(double deg) {
        double e = Math.toDegrees(Angle.normalizeSigned(Math.toRadians(deg)));
        if (e > 90.0) e -= 180.0;
        if (e < -90.0) e += 180.0;
        return e;
    }
}
