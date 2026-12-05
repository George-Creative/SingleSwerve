package org.firstinspires.ftc.teamcode.pedro.swerve;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.SwerveConstants;

import java.util.Locale;

/**
 * 【Pedro Swerve 調適步驟 4】自動順／逆時針原地旋轉驗證與 Pinpoint 航向檢查
 *
 * 使用真正的 SwerveConstants.create(hardwareMap)（與正式比賽 100% 相同）。
 * 建議先「架空」確認 4 顆輪子切線方向與 podOffset 正確，再放地板落地實測旋轉是否原地穩定、無走偏。
 *
 * 預設按下 START 後會自動執行「順時針 (CW) → 短暫停頓 → 逆時針 (CCW) → 短暫停頓」循環旋轉。
 *
 * 手把操作：
 *   方向鍵 上 : 自動順／逆時針交替旋轉（預設）
 *   方向鍵 右 : 持續自動順時針旋轉 (CW)
 *   方向鍵 左 : 持續自動逆時針旋轉 (CCW)
 *   B        : 暫停／恢復旋轉輸出
 *   LB / RB  : 降低／提高旋轉功率（每次 0.05）
 *   A        : 歸零 Pinpoint 位姿 (0, 0, 0)
 *   X        : 開關 Drivetrain 詳細除錯資訊
 */
@Configurable
@TeleOp(name = "4. Swerve旋轉測試", group = "Pedro test")
public class SwerveTurnTest extends OpMode {
    // 可透過 Panels 即時調整的參數
    public static double turnPower = 0.25;          // 自動旋轉功率 (0.05 ~ 0.80)
    public static double turnDurationSec = 2.5;     // 單一方向持續旋轉時間（秒）
    public static double pauseDurationSec = 0.5;    // 順／逆時針切換前的停頓時間（秒，設 0 則直接切換）
    public static boolean startClockwise = true;    // true = 先順時針再逆時針；false = 先逆時針再順時針

    private enum TurnMode {
        AUTO_ALTERNATE("自動順/逆時針交替"),
        AUTO_CW("持續自動順時針 (CW)"),
        AUTO_CCW("持續自動逆時針 (CCW)");

        final String displayName;

        TurnMode(String displayName) {
            this.displayName = displayName;
        }
    }

    private enum AutoPhase {
        ROTATING_CW("順時針旋轉 (CW)"),
        PAUSE_TO_CCW("停頓（準備切逆時針）"),
        ROTATING_CCW("逆時針旋轉 (CCW)"),
        PAUSE_TO_CW("停頓（準備切順時針）");

        final String displayName;

        AutoPhase(String displayName) {
            this.displayName = displayName;
        }
    }

    private Follower follower;
    private TelemetryManager panelsTelemetry;
    private final ElapsedTime phaseTimer = new ElapsedTime();

    private TurnMode mode = TurnMode.AUTO_ALTERNATE;
    private AutoPhase autoPhase = AutoPhase.ROTATING_CW;
    private boolean paused = false;
    private boolean debugStringEnabled = false;
    private int completedHalfTurns = 0;

    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        follower = SwerveConstants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));
        follower.update();
    }

    @Override
    public void init_loop() {
        handlePowerAdjust();
        if (gamepad1.xWasPressed()) {
            debugStringEnabled = !debugStringEnabled;
        }

        telemetry.addLine("【步驟 4】自動順／逆時針原地旋轉驗證（建議先架空確認再落地）");
        telemetry.addData("自動設定", String.format(Locale.US,
                "功率=%.2f | 單向=%.1fs | 停頓=%.1fs | 起始=%s",
                getClampedTurnPower(), getSafeTurnDuration(), getSafePauseDuration(),
                startClockwise ? "順時針(CW)" : "逆時針(CCW)"));
        telemetry.addLine("START 開始自動順/逆時針旋轉｜方向鍵 上=交替 / 右=順時針 / 左=逆時針");
        telemetry.addLine("B=暫停恢復 | LB/RB=調功率 | A=歸零位姿 | X=詳細除錯");
        telemetry.update();
        follower.update();
    }

    @Override
    public void start() {
        follower.setPose(new Pose(0, 0, 0));
        follower.update();
        mode = TurnMode.AUTO_ALTERNATE;
        autoPhase = startClockwise ? AutoPhase.ROTATING_CW : AutoPhase.ROTATING_CCW;
        paused = false;
        completedHalfTurns = 0;
        phaseTimer.reset();
    }

    @Override
    public void loop() {
        handlePowerAdjust();

        if (gamepad1.bWasPressed()) {
            paused = !paused;
            phaseTimer.reset();
        }
        if (gamepad1.aWasPressed()) {
            follower.setPose(new Pose(0, 0, 0));
        }
        if (gamepad1.xWasPressed()) {
            debugStringEnabled = !debugStringEnabled;
        }
        if (gamepad1.dpadUpWasPressed()) {
            mode = TurnMode.AUTO_ALTERNATE;
            autoPhase = startClockwise ? AutoPhase.ROTATING_CW : AutoPhase.ROTATING_CCW;
            paused = false;
            phaseTimer.reset();
        } else if (gamepad1.dpadRightWasPressed()) {
            mode = TurnMode.AUTO_CW;
            paused = false;
            phaseTimer.reset();
        } else if (gamepad1.dpadLeftWasPressed()) {
            mode = TurnMode.AUTO_CCW;
            paused = false;
            phaseTimer.reset();
        }

        double power = getClampedTurnPower();
        double turnCmd = 0.0;
        String phaseText;

        if (paused) {
            turnCmd = 0.0;
            phaseText = "已暫停（按 B 恢復）";
        } else if (mode == TurnMode.AUTO_CW) {
            // Pedro 座標系：正值 = 逆時針(CCW)，負值 = 順時針(CW)
            turnCmd = -power;
            phaseText = String.format(Locale.US, "持續順時針 (CW) %.1fs", phaseTimer.seconds());
        } else if (mode == TurnMode.AUTO_CCW) {
            turnCmd = power;
            phaseText = String.format(Locale.US, "持續逆時針 (CCW) %.1fs", phaseTimer.seconds());
        } else {
            double turnDur = getSafeTurnDuration();
            double pauseDur = getSafePauseDuration();
            double elapsed = phaseTimer.seconds();

            switch (autoPhase) {
                case ROTATING_CW:
                    turnCmd = -power;
                    phaseText = String.format(Locale.US, "%s（剩餘 %.1fs）",
                            autoPhase.displayName, Math.max(0.0, turnDur - elapsed));
                    if (elapsed >= turnDur) {
                        completedHalfTurns++;
                        autoPhase = (pauseDur > 0.0) ? AutoPhase.PAUSE_TO_CCW : AutoPhase.ROTATING_CCW;
                        phaseTimer.reset();
                    }
                    break;

                case PAUSE_TO_CCW:
                    turnCmd = 0.0;
                    phaseText = String.format(Locale.US, "%s（剩餘 %.1fs）",
                            autoPhase.displayName, Math.max(0.0, pauseDur - elapsed));
                    if (elapsed >= pauseDur) {
                        autoPhase = AutoPhase.ROTATING_CCW;
                        phaseTimer.reset();
                    }
                    break;

                case ROTATING_CCW:
                    turnCmd = power;
                    phaseText = String.format(Locale.US, "%s（剩餘 %.1fs）",
                            autoPhase.displayName, Math.max(0.0, turnDur - elapsed));
                    if (elapsed >= turnDur) {
                        completedHalfTurns++;
                        autoPhase = (pauseDur > 0.0) ? AutoPhase.PAUSE_TO_CW : AutoPhase.ROTATING_CW;
                        phaseTimer.reset();
                    }
                    break;

                case PAUSE_TO_CW:
                default:
                    turnCmd = 0.0;
                    phaseText = String.format(Locale.US, "%s（剩餘 %.1fs）",
                            autoPhase.displayName, Math.max(0.0, pauseDur - elapsed));
                    if (elapsed >= pauseDur) {
                        autoPhase = AutoPhase.ROTATING_CW;
                        phaseTimer.reset();
                    }
                    break;
            }
        }

        follower.manual(new DrivePowers(0.0, 0.0, turnCmd));
        follower.update();

        Pose pose = follower.pose();
        double headingDeg = Math.toDegrees(pose.heading());
        int completedCycles = completedHalfTurns / 2;

        telemetry.addData("模式", mode.displayName + " | 功率=" + String.format(Locale.US, "%.2f", power));
        telemetry.addData("目前階段", phaseText);
        telemetry.addData("旋轉指令 (turn)", String.format(Locale.US, "%+.2f（+逆時針 / -順時針）", turnCmd));
        if (mode == TurnMode.AUTO_ALTERNATE) {
            telemetry.addData("完成循環次數", completedCycles);
        }
        telemetry.addData("Pinpoint 位姿", String.format(Locale.US,
                "X=%+.2f in | Y=%+.2f in | H=%+.2f°", pose.x(), pose.y(), headingDeg));
        telemetry.addLine("方向鍵 上=交替 / 右=順時針 / 左=逆時針 | B=暫停 | LB/RB=調功率 | A=歸零 | X=除錯");

        if (debugStringEnabled) {
            telemetry.addLine("Drivetrain Debug:\n" + follower.drivetrain.debug());
        }

        panelsTelemetry.addData("mode", mode.name());
        panelsTelemetry.addData("phase", paused ? "PAUSED" : autoPhase.name());
        panelsTelemetry.addData("cmdTurn", turnCmd);
        panelsTelemetry.addData("poseX", pose.x());
        panelsTelemetry.addData("poseY", pose.y());
        panelsTelemetry.addData("headingDeg", headingDeg);
        panelsTelemetry.addData("completedCycles", completedCycles);

        telemetry.update();
        panelsTelemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.manual(0, 0, 0);
        }
    }

    private void handlePowerAdjust() {
        if (gamepad1.leftBumperWasPressed()) {
            turnPower = round2(Math.max(0.05, getClampedTurnPower() - 0.05));
        }
        if (gamepad1.rightBumperWasPressed()) {
            turnPower = round2(Math.min(0.80, getClampedTurnPower() + 0.05));
        }
    }

    private static double getClampedTurnPower() {
        return Math.max(0.05, Math.min(0.80, Math.abs(turnPower)));
    }

    private static double getSafeTurnDuration() {
        return Math.max(0.3, turnDurationSec);
    }

    private static double getSafePauseDuration() {
        return Math.max(0.0, pauseDurationSec);
    }

    private static double round2(double v) {
        return Math.round(v * 100.0) / 100.0;
    }
}
