package org.firstinspires.ftc.teamcode.pedro.swerve;

import static com.pedropathing.api.Paths.line;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.SwerveConstants;

import java.util.Locale;

/**
 * 【Pedro Swerve 調適步驟 5】直線往復測試（預設前進 48 inch → 倒退 48 inch 無限循環）
 *
 * 使用 SwerveConstants.create(hardwareMap) 執行 Pedro Follower 路徑追蹤：
 *   前進路徑：(0, 0, 0°) -> (48, 0, 0°)
 *   倒退路徑：(48, 0, 0°) -> (0, 0, 0°)
 *
 * 手把操作：
 *   B : 暫停／恢復循環追蹤
 *   A : 歸零位姿 (0, 0, 0) 並重新從前進 48 inch 開始
 *   X : 開關 Drivetrain 詳細除錯資訊
 */
@Configurable
@TeleOp(name = "5. Swerve直線測試", group = "Pedro test")
public class SwerveLineTest extends OpMode {
    // 可透過 Panels 即時調整的參數
    public static double distanceInch = 48.0;   // 前進與倒退的距離（inch）
    public static double pauseAtEndSec = 0.0;   // 到達端點後的停留時間（秒，0 = 立即折返）

    private Follower follower;
    private TelemetryManager panelsTelemetry;
    private final ElapsedTime pauseTimer = new ElapsedTime();

    private Path forwardPath;
    private Path backwardPath;
    private double builtDistance = Double.NaN;

    private boolean goingForward = true;
    private boolean waitingAtEnd = false;
    private boolean paused = false;
    private boolean debugStringEnabled = false;
    private int completedCycles = 0;

    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        follower = SwerveConstants.create(hardwareMap);
        follower.setPose(Pose.zero());
        follower.update();
        rebuildPathsIfNeeded();
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) {
            debugStringEnabled = !debugStringEnabled;
        }
        follower.update();

        double dist = getSafeDistance();
        telemetry.addLine(String.format(Locale.US,
                "【步驟 5】Swerve 直線往復測試：前進 %.1f in ↔ 倒退 %.1f in 循環", dist, dist));
        telemetry.addData("參數", String.format(Locale.US,
                "距離=%.1f in | 端點停頓=%.2fs（可在 Panels 調整）", dist, getSafePauseSec()));
        telemetry.addLine("按 START 開始循環｜B=暫停恢復｜A=歸零重來｜X=除錯");
        telemetry.update();
    }

    @Override
    public void start() {
        restartLineTest();
    }

    @Override
    public void loop() {
        if (gamepad1.xWasPressed()) {
            debugStringEnabled = !debugStringEnabled;
        }
        if (gamepad1.aWasPressed()) {
            restartLineTest();
        }
        if (gamepad1.bWasPressed()) {
            paused = !paused;
            if (paused) {
                follower.manual(0.0, 0.0, 0.0);
            } else {
                waitingAtEnd = false;
                rebuildPathsIfNeeded();
                follower.follow(goingForward ? forwardPath : backwardPath);
            }
        }

        if (paused) {
            follower.manual(0.0, 0.0, 0.0);
            follower.update();
        } else {
            follower.update();
            double pauseSec = getSafePauseSec();

            if (waitingAtEnd) {
                if (pauseTimer.seconds() >= pauseSec) {
                    waitingAtEnd = false;
                    switchDirectionAndFollow();
                }
            } else if (follower.atParametricEnd()) {
                if (pauseSec > 0.0) {
                    waitingAtEnd = true;
                    pauseTimer.reset();
                } else {
                    switchDirectionAndFollow();
                }
            }
        }

        Pose pose = follower.pose();
        double headingDeg = Math.toDegrees(pose.heading());
        double targetX = goingForward ? builtDistance : 0.0;
        double errX = targetX - pose.x();
        double errY = -pose.y();

        String status;
        if (paused) {
            status = "已暫停（按 B 恢復）";
        } else if (waitingAtEnd) {
            status = String.format(Locale.US, "端點停頓中（剩餘 %.2fs）",
                    Math.max(0.0, getSafePauseSec() - pauseTimer.seconds()));
        } else if (goingForward) {
            status = String.format(Locale.US, "前進中 (0 → %.1f in)", builtDistance);
        } else {
            status = String.format(Locale.US, "倒退中 (%.1f → 0 in)", builtDistance);
        }

        telemetry.addData("狀態", status);
        telemetry.addData("完成往返次數", completedCycles);
        telemetry.addData("目前位姿", String.format(Locale.US,
                "X=%+.2f in | Y=%+.2f in | H=%+.2f°", pose.x(), pose.y(), headingDeg));
        telemetry.addData("終點誤差", String.format(Locale.US,
                "targetX=%.1f | errX=%+.2f in | errY=%+.2f in", targetX, errX, errY));
        telemetry.addLine("操作：B=暫停恢復 | A=歸零重來 | X=詳細除錯");

        if (debugStringEnabled) {
            telemetry.addLine("Drivetrain Debug:\n" + follower.drivetrain.debug());
        }

        panelsTelemetry.addData("goingForward", goingForward);
        panelsTelemetry.addData("paused", paused);
        panelsTelemetry.addData("targetX", targetX);
        panelsTelemetry.addData("poseX", pose.x());
        panelsTelemetry.addData("poseY", pose.y());
        panelsTelemetry.addData("headingDeg", headingDeg);
        panelsTelemetry.addData("errX", errX);
        panelsTelemetry.addData("errY", errY);
        panelsTelemetry.addData("completedCycles", completedCycles);

        telemetry.update();
        panelsTelemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.manual(0.0, 0.0, 0.0);
        }
    }

    private void restartLineTest() {
        paused = false;
        waitingAtEnd = false;
        goingForward = true;
        completedCycles = 0;
        follower.setPose(Pose.zero());
        follower.update();
        rebuildPathsIfNeeded();
        follower.follow(forwardPath);
    }

    private void switchDirectionAndFollow() {
        goingForward = !goingForward;
        if (goingForward) {
            completedCycles++;
        }
        rebuildPathsIfNeeded();
        follower.follow(goingForward ? forwardPath : backwardPath);
    }

    private void rebuildPathsIfNeeded() {
        double dist = getSafeDistance();
        if (dist == builtDistance && forwardPath != null && backwardPath != null) {
            return;
        }
        builtDistance = dist;
        Pose endPose = new Pose(dist, 0.0, 0.0);
        forwardPath = line(Pose.zero(), endPose).constant(0.0);
        backwardPath = line(endPose, Pose.zero()).constant(0.0);
    }

    private static double getSafeDistance() {
        return Math.max(6.0, Math.abs(distanceInch));
    }

    private static double getSafePauseSec() {
        return Math.max(0.0, pauseAtEndSec);
    }
}
