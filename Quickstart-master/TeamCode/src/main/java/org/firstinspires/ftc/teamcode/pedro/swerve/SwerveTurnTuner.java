package org.firstinspires.ftc.teamcode.pedro.swerve;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.SwerveConstants;

import java.util.Locale;

/**
 * 【Pedro Swerve 調適步驟 4】全車運動學、旋轉方向、橫移直行與 Pinpoint 定位驗收
 *
 * 使用真正的 Constants.create(hardwareMap)（與正式比賽 100% 相同）。
 * 建議先「架空」測完以下 3 項確認無互相扯後腿，再放地板落地實測：
 * 1. 按住 方向鍵上/下/左/右：純前進/後退/左移/右移（速度 0.25）— 驗證直行與橫移無走偏。
 * 2. 按住 B 鍵：純原地左轉（逆時針 0.25）— 驗證 4 顆輪子切線方向與 podOffset 座標是否正確。
 * 3. 左搖桿平移 + 右搖桿旋轉：自由試開（按 Y 切換車體座標 / 場地座標，按 A 歸零 Pinpoint 與航向）。
 *
 * 其他按鍵：
 *   LB / RB : 切換限速檔位（0.25 / 0.45 / 0.70）
 *   X       : 開關 Drivetrain 詳細除錯資訊
 */
@TeleOp(name = "4. Swerve Full Drive & Turn Verify", group = "Pedro Swerve")
public class SwerveTurnTuner extends OpMode {
    private static final double[] SPEED_PRESETS = {0.25, 0.45, 0.70};
    private static final double CARDINAL_TEST_POWER = 0.25;

    private Follower follower;
    private TelemetryManager panelsTelemetry;

    private int speedLevel = 1; // 預設 0.45
    private boolean fieldCentric = false;
    private boolean debugStringEnabled = false;
    private double headingOffsetRad = 0.0;

    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        follower = SwerveConstants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));
        follower.update();
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) {
            debugStringEnabled = !debugStringEnabled;
        }
        telemetry.addLine("【步驟 4】全車 Swerve 運動學與 Pinpoint 驗收（建議先架空確認再落地）");
        telemetry.addLine("方向鍵=純直行/橫移(0.25) | 按住B=原地左轉(0.25) | 搖桿=自由試開");
        telemetry.addLine("Y=切換車體/場地座標 | A=歸零位姿 | LB/RB=限速 | X=詳細除錯");
        telemetry.update();
        follower.update();
    }

    @Override
    public void start() {
        follower.setPose(new Pose(0, 0, 0));
        follower.update();
        headingOffsetRad = follower.pose().heading();
    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) {
            fieldCentric = !fieldCentric;
        }
        if (gamepad1.aWasPressed()) {
            follower.setPose(new Pose(0, 0, 0));
            headingOffsetRad = 0.0;
        }
        if (gamepad1.xWasPressed()) {
            debugStringEnabled = !debugStringEnabled;
        }
        if (gamepad1.leftBumperWasPressed()) {
            speedLevel = Math.max(0, speedLevel - 1);
        }
        if (gamepad1.rightBumperWasPressed()) {
            speedLevel = Math.min(SPEED_PRESETS.length - 1, speedLevel + 1);
        }

        double maxSpd = SPEED_PRESETS[speedLevel];
        double fwd, str, turn;
        String activeTest;

        if (gamepad1.b) {
            // 純原地左轉（CCW），最直接檢查 podOffset 與 encoderReversed
            fwd = 0.0;
            str = 0.0;
            turn = CARDINAL_TEST_POWER;
            activeTest = "按住B：純原地左轉 (0.25)";
        } else if (gamepad1.dpad_up) {
            fwd = CARDINAL_TEST_POWER; str = 0.0; turn = 0.0;
            activeTest = "方向鍵上：純前進 (0.25)";
        } else if (gamepad1.dpad_down) {
            fwd = -CARDINAL_TEST_POWER; str = 0.0; turn = 0.0;
            activeTest = "方向鍵下：純後退 (0.25)";
        } else if (gamepad1.dpad_left) {
            fwd = 0.0; str = CARDINAL_TEST_POWER; turn = 0.0;
            activeTest = "方向鍵左：純左平移 (0.25)";
        } else if (gamepad1.dpad_right) {
            fwd = 0.0; str = -CARDINAL_TEST_POWER; turn = 0.0;
            activeTest = "方向鍵右：純右平移 (0.25)";
        } else {
            fwd = -gamepad1.left_stick_y * maxSpd;
            str = -gamepad1.left_stick_x * maxSpd;
            turn = -gamepad1.right_stick_x * maxSpd;
            activeTest = fieldCentric ? "搖桿試開 (場地座標)" : "搖桿試開 (車體座標)";
        }

        DrivePowers powers;
        if (fieldCentric && !gamepad1.b && !gamepad1.dpad_up && !gamepad1.dpad_down
                && !gamepad1.dpad_left && !gamepad1.dpad_right) {
            powers = ManualDrive.fieldCentric(
                    fwd, str, turn,
                    follower.pose().heading() - headingOffsetRad
            );
        } else {
            powers = new DrivePowers(fwd, str, turn);
        }

        follower.manual(powers);
        follower.update();

        Pose pose = follower.pose();
        double headingDeg = Math.toDegrees(pose.heading());

        telemetry.addData("模式", activeTest + " | 限速=" + maxSpd);
        telemetry.addData("指令 (fwd, str, turn)", String.format(Locale.US, "%+.2f, %+.2f, %+.2f", fwd, str, turn));
        telemetry.addData("Pinpoint 位姿", String.format(Locale.US,
                "X=%+.2f in | Y=%+.2f in | H=%+.2f°", pose.x(), pose.y(), headingDeg));
        telemetry.addLine("按 A 歸零位姿｜按 Y 切換場地座標｜按 X 顯示各輪詳細資訊");

        if (debugStringEnabled) {
            telemetry.addLine("Drivetrain Debug:\n" + follower.drivetrain.debug());
        }

        panelsTelemetry.addData("poseX", pose.x());
        panelsTelemetry.addData("poseY", pose.y());
        panelsTelemetry.addData("headingDeg", headingDeg);
        panelsTelemetry.addData("cmdFwd", fwd);
        panelsTelemetry.addData("cmdStr", str);
        panelsTelemetry.addData("cmdTurn", turn);

        telemetry.update();
        panelsTelemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.manual(0, 0, 0);
        }
    }
}
