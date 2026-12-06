package org.firstinspires.ftc.teamcode.pedro.swerve;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.revhub.drivetrains.CoaxialPod;
import com.pedropathing.revhub.drivetrains.CoaxialPodConfig;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.teamcode.pedro.SwerveConstants;

import java.util.List;
import java.util.Locale;

/**
 * 【Pedro Swerve 調適步驟 2】零點角度 (angleOffsetRad)、編碼器方向與驅動馬達方向校正
 *
 * 使用流程（建議先架空車體）：
 * 1. 不按任何鍵（馬達與伺服放鬆）：
 *    a. 檢查 encoderReversed：從車頂俯視，用手「逆時針」轉輪子，
 *       若 raw 角度遞增 -> SwerveConstants 設 c.encoderReversed.set(true)；
 *       若 raw 角度遞減（順時針遞增）-> 設 c.encoderReversed.set(false)（預設）。
 *    b. 用直尺將 4 顆輪子擺正指向車頭正前方（注意 4 輪傘齒／驅動面方向一致，避免差 180°），
 *       直接抄下畫面顯示的「建議Offset」填入 SwerveConstants.java：
 *       c.angleOffsetRad.set(Math.toRadians(該數值));
 * 2. 填完 SwerveConstants.java 並重新部署後，再回到本程式驗證：
 *    a. 按住 Y 鍵：4 輪「強制不翻轉」轉回真實 0°（即使原本在 ±180° 也會完整轉回 0°），確認 4 輪筆直朝正前。
 *    b. 按住 B 鍵：以 Pedro 預設最短路徑對齊正前（畫面會標註正向 0° 或 180° 翻轉）。
 *    c. 按住 A 鍵：4 輪先對齊至 ±15° 內再以低速 0.22 向前滾動（放開即停），
 *       確認 4 顆輪子都是「往前推進」；若哪顆往後轉，就反轉該顆的 driveDirection（或檢查 Offset 是否差 180°）。
 */
@TeleOp(name = "2. 編碼器偏移值調適", group = "SwerveTuner")
public class SwerveOffsetsTuner extends OpMode {
    private static final double TEST_DRIVE_POWER = 0.22;
    private static final double DRIVE_ALIGN_TOLERANCE_DEG = 15.0;
    private static final double FORCE_ZERO_STEP_DEG = 65.0;

    private static final String[] LABELS = {"LF", "RF", "LB", "RB"};

    private CoaxialPodConfig[] configs;
    private CoaxialPod[] pods;
    private AnalogInput[] encoders;

    private List<LynxModule> lynxModules;
    private TelemetryManager panelsTelemetry;

    @Override
    public void init() {
        configs = new CoaxialPodConfig[]{
                SwerveConstants.leftFront,
                SwerveConstants.rightFront,
                SwerveConstants.leftBack,
                SwerveConstants.rightBack
        };
        pods = new CoaxialPod[4];
        encoders = new AnalogInput[4];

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
            encoders[i] = hardwareMap.get(AnalogInput.class, configs[i].servoEncoderName.get());
        }
    }

    @Override
    public void init_loop() {
        clearBulkCaches();
        telemetry.addLine("【步驟 2】零點校正與驅動方向驗證（請先架空車體）");
        telemetry.addLine("按 START 後：不按鍵=讀 Offset｜按住 Y=強制回真實0°｜B=對齊｜A=對齊後低速驅動");
        for (int i = 0; i < 4; i++) {
            boolean encRev = configs[i].encoderReversed.get();
            double v = encoders[i].getVoltage();
            double rawDeg = norm360(Math.toDegrees(pods[i].getRawAngleRad()));
            double recommendedOffsetDeg = encRev ? norm360(rawDeg - 180.0) : rawDeg;
            telemetry.addData(LABELS[i], String.format(Locale.US,
                    "V=%.3f | raw=%6.2f° | 建議Offset=%6.2f°", v, rawDeg, recommendedOffsetDeg));
        }
        telemetry.update();
    }

    @Override
    public void loop() {
        clearBulkCaches();

        boolean holdDrive = gamepad1.a;
        boolean holdAlign = gamepad1.b;
        boolean holdForceZero = gamepad1.y;

        if (holdDrive) {
            telemetry.addLine("【驗證驅動】按住 A：對齊至 ±15° 內後低速前進 (0.22) — 確認 4 輪都朝前推進！");
        } else if (holdForceZero) {
            telemetry.addLine("【強制回真實 0°】按住 Y：不允許 180° 翻轉，全部強制轉回真實 0°！");
        } else if (holdAlign) {
            telemetry.addLine("【對齊中】按住 B：Pedro 最短路徑對齊（留意下方是否標示 180°翻轉）");
        } else {
            telemetry.addLine("【放鬆讀值】用直尺擺正 4 輪（傘齒同側），抄「建議Offset」填入 SwerveConstants.java");
            telemetry.addLine("操作：按住 Y=強制回真實0°｜B=最短路徑對齊｜A=對齊後低速驅動");
        }

        // Pedro 車頭正前方在 wheel-space 為 +PI/2 (90°)
        double forwardWheelTheta = Math.PI / 2.0;

        for (int i = 0; i < 4; i++) {
            boolean encRev = configs[i].encoderReversed.get();
            double bodyDeg = encAngleToBodyDeg(Angle.normalize(pods[i].getAngle()), encRev);
            double axisErrDeg = normAxisErrDeg(-bodyDeg);

            if (holdDrive) {
                double cmdDrive = (Math.abs(axisErrDeg) <= DRIVE_ALIGN_TOLERANCE_DEG) ? TEST_DRIVE_POWER : 0.0;
                pods[i].move(forwardWheelTheta, cmdDrive, false);
            } else if (holdForceZero) {
                // 若距離 0° 超過 75°，分段給中繼目標（每次拉近 65° < 90°），避免 CoaxialPod 自動翻轉至 180°
                double targetBodyDeg = (Math.abs(bodyDeg) > 75.0)
                        ? bodyDeg - Math.signum(bodyDeg) * FORCE_ZERO_STEP_DEG
                        : 0.0;
                double targetWheelTheta = Angle.normalize(Math.PI / 2.0 + Math.toRadians(targetBodyDeg));
                pods[i].move(targetWheelTheta, 0.0, false);
            } else if (holdAlign) {
                pods[i].move(forwardWheelTheta, 0.0, false);
            } else {
                pods[i].setServoPower(0.0);
                pods[i].setMotorPower(0.0);
            }

            double v = encoders[i].getVoltage();
            double rawDeg = norm360(Math.toDegrees(pods[i].getRawAngleRad()));
            double recommendedOffsetDeg = encRev ? norm360(rawDeg - 180.0) : rawDeg;
            boolean isFlipped180 = Math.abs(bodyDeg) > 90.0;
            String faceTag = isFlipped180 ? "翻轉180°!" : "正向0°";

            String line = String.format(Locale.US,
                    "V=%.3f | raw=%6.2f° | 建議Offset=%6.2f° | 車體=%+6.1f°(%s) | rev=%s",
                    v, rawDeg, recommendedOffsetDeg, bodyDeg, faceTag, encRev ? "T" : "F");
            telemetry.addData(LABELS[i], line);

            panelsTelemetry.addData(LABELS[i] + "_voltage", v);
            panelsTelemetry.addData(LABELS[i] + "_rawDeg", rawDeg);
            panelsTelemetry.addData(LABELS[i] + "_recommendedOffsetDeg", recommendedOffsetDeg);
            panelsTelemetry.addData(LABELS[i] + "_bodyDeg", bodyDeg);
            panelsTelemetry.addData(LABELS[i] + "_flipped180", isFlipped180);
        }

        telemetry.update();
        panelsTelemetry.update();
    }

    @Override
    public void stop() {
        if (pods != null) {
            for (int i = 0; i < pods.length; i++) {
                if (pods[i] != null) {
                    pods[i].setServoPower(0.0);
                    pods[i].setMotorPower(0.0);
                    pods[i] = null;
                }
            }
            pods = null;
        }
        if (encoders != null) {
            for (int i = 0; i < encoders.length; i++) {
                encoders[i] = null;
            }
            encoders = null;
        }
        configs = null;
        lynxModules = null;
        panelsTelemetry = null;
    }

    private void clearBulkCaches() {
        if (lynxModules == null) {
            return;
        }
        for (LynxModule hub : lynxModules) {
            hub.clearBulkCache();
        }
    }

    private static double norm360(double deg) {
        return ((deg % 360.0) + 360.0) % 360.0;
    }

    private static double normAxisErrDeg(double deg) {
        double e = Math.toDegrees(Angle.normalizeSigned(Math.toRadians(deg)));
        if (e > 90.0) e -= 180.0;
        if (e < -90.0) e += 180.0;
        return e;
    }

    private static double encAngleToBodyDeg(double actualEncRad, boolean encRev) {
        double u = Angle.normalize(actualEncRad - Math.PI / 2.0);
        double wheelTheta = encRev ? u : Angle.normalize(2.0 * Math.PI - u);
        return Math.toDegrees(Angle.normalizeSigned(wheelTheta - Math.PI / 2.0));
    }
}
