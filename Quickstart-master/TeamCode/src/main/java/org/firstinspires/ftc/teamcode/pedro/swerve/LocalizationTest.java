package org.firstinspires.ftc.teamcode.pedro.swerve;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.SwerveConstants;

import java.util.Locale;
import java.util.Map;

/**
 * Pedro Pathing 3.0.2 Swerve LocalizationTest（完全對齊官方文件流程）
 *
 * 用途：
 * 1. 【量測 Angle Offset】：
 *    先確認 Constants.driveConfig 為 ZeroPowerBehavior.IGNORE_ANGLE_CHANGES，
 *    執行本程式後按 A 開啟 Drivetrain Debug，不推搖桿、手動把 4 顆輪子對齊車頭正前，
 *    直接抄下每顆 Pod 的 rawAngleRad（弧度）或 rawAngleDeg（度數）填入 Constants.java：
 *      c.angleOffsetRad.set(rawAngleRad);  或  c.angleOffsetRad.set(Math.toRadians(rawAngleDeg));
 * 2. 【驗證 Pinpoint 定位與手動操控】：
 *    左搖桿前後/平移、右搖桿旋轉，即時監控場地座標 (x, y, heading)，按 X 歸零位姿。
 *
 * 按鍵：
 *   A : 開關 Drivetrain Debug（顯示 4 顆 Pod 的 rawAngleRad / rawAngleDeg / offset 後角度）
 *   X : 將 Pinpoint 位姿歸零為 (0, 0, 0)
 *   左搖桿 / 右搖桿 : 車體座標手動駕駛（搖桿放開時依 IGNORE_ANGLE_CHANGES 停止轉向伺服）
 */
@TeleOp(name = "LocalizationTest", group = "Pedro Swerve")
public class LocalizationTest extends OpMode {
    private static final String[] POD_NAMES = {"leftFront", "rightFront", "leftBack", "rightBack"};
    private static final String[] POD_LABELS = {"LF", "RF", "LB", "RB"};

    private Follower follower;
    private TelemetryManager panelsTelemetry;
    private boolean debugStringEnabled = true; // 預設開啟，按 A 可切換

    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        follower = SwerveConstants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));
        follower.update();
    }

    @Override
    public void init_loop() {
        if (gamepad1.aWasPressed() || gamepad2.aWasPressed()) {
            debugStringEnabled = !debugStringEnabled;
        }
        follower.update();

        telemetry.addLine("【LocalizationTest】按 START 開始（請確認 driveConfig 為 IGNORE_ANGLE_CHANGES）");
        telemetry.addLine("Drivetrain Debug: " + (debugStringEnabled ? "開啟" : "關閉") + "（按 A 切換）");
        if (debugStringEnabled) {
            appendPodAngles(follower.drivetrain.debug());
        }
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(new Pose(0, 0, 0));
        follower.update();
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed() || gamepad2.aWasPressed()) {
            debugStringEnabled = !debugStringEnabled;
        }
        if (gamepad1.xWasPressed() || gamepad2.xWasPressed()) {
            follower.setPose(new Pose(0, 0, 0));
        }

        // 手動車體座標驅動（搖桿未推且設為 IGNORE_ANGLE_CHANGES 時可自由手轉輪子量 Offset）
        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );
        follower.update();

        Pose pose = follower.pose();
        double headingDeg = Math.toDegrees(pose.heading());

        telemetry.addData("Pose X (in)", String.format(Locale.US, "%.2f", pose.x()));
        telemetry.addData("Pose Y (in)", String.format(Locale.US, "%.2f", pose.y()));
        telemetry.addData("Heading (deg / rad)", String.format(Locale.US, "%.2f° / %.4f rad", headingDeg, pose.heading()));
        telemetry.addLine("按 A 切換 Debug（目前：" + (debugStringEnabled ? "開" : "關") + "）｜按 X 歸零位姿");

        panelsTelemetry.addData("x", pose.x());
        panelsTelemetry.addData("y", pose.y());
        panelsTelemetry.addData("headingDeg", headingDeg);
        panelsTelemetry.addData("headingRad", pose.heading());

        if (debugStringEnabled) {
            Map<String, Object> debugMap = follower.drivetrain.debug();
            appendPodAngles(debugMap);
        }

        telemetry.update();
        panelsTelemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.manual(0, 0, 0);
        }
    }

    @SuppressWarnings("unchecked")
    private void appendPodAngles(Map<String, Object> debugMap) {
        if (debugMap == null) return;
        for (int i = 0; i < POD_NAMES.length; i++) {
            Object entry = debugMap.get(POD_NAMES[i]);
            if (entry instanceof Map) {
                Map<String, Object> podMap = (Map<String, Object>) entry;
                double rawRad = toDouble(podMap.get("rawAngleRad"));
                double rawDeg = toDouble(podMap.get("rawAngleDeg"));
                double offDeg = toDouble(podMap.get("angleAfterOffsetDeg"));
                telemetry.addData(POD_LABELS[i], String.format(Locale.US,
                        "raw=%.4f rad (%.2f°) | afterOff=%.2f°", rawRad, rawDeg, offDeg));
                panelsTelemetry.addData(POD_LABELS[i] + "_rawRad", rawRad);
                panelsTelemetry.addData(POD_LABELS[i] + "_rawDeg", rawDeg);
                panelsTelemetry.addData(POD_LABELS[i] + "_afterOffDeg", offDeg);
            }
        }
    }

    private static double toDouble(Object o) {
        return (o instanceof Number) ? ((Number) o).doubleValue() : 0.0;
    }
}
