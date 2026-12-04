package org.firstinspires.ftc.teamcode.pedro.swerve;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.revhub.drivetrains.CoaxialPod;
import com.pedropathing.revhub.drivetrains.CoaxialPodConfig;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.SwerveConstants;

import java.util.List;
import java.util.Locale;

/**
 * 【Pedro Swerve 調適步驟 2】零點角度 (angleOffsetRad)、編碼器方向與驅動馬達方向校正
 *
 * 使用流程（建議先架空車體）：
 * 1. 不按任何鍵（馬達與伺服放鬆）：
 *    a. 檢查 encoderReversed：從車頂俯視，用手「逆時針」轉輪子，
 *       若 raw 角度遞增 -> Constants 設 c.encoderReversed.set(true)；
 *       若 raw 角度遞減（順時針遞增）-> 設 c.encoderReversed.set(false)（預設）。
 *    b. 用直尺將 4 顆輪子擺正指向車頭正前方，直接抄下畫面顯示的「建議填入 Offset」：
 *       c.angleOffsetRad.set(Math.toRadians(該數值));
 * 2. 填完 Constants.java 並重新部署後，再回到本程式驗證：
 *    a. 按住 B 鍵：4 輪自動對齊 0°（只轉向不驅動），目視確認 4 輪都筆直朝正前。
 *    b. 按住 A 鍵：4 輪對齊 0° 並以低速 0.22 向前滾動（放開即停），
 *       確認 4 顆輪子都是「往前推進」；若哪顆往後轉，就反轉該顆的 driveDirection。
 */
@TeleOp(name = "2. Swerve Offset & DriveDir Tuner", group = "Pedro Swerve")
public class SwerveOffsetsTuner extends OpMode {
    private static final double TEST_DRIVE_POWER = 0.22;

    private final CoaxialPodConfig[] configs = {
            SwerveConstants.leftFront,
            SwerveConstants.rightFront,
            SwerveConstants.leftBack,
            SwerveConstants.rightBack
    };
    private final String[] labels = {"LF", "RF", "LB", "RB"};
    private final CoaxialPod[] pods = new CoaxialPod[4];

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
            pods[i] = new CoaxialPod(hardwareMap, configs[i]);
            pods[i].setMotorToFloat();
            pods[i].setServoPower(0.0);
            pods[i].setMotorPower(0.0);
        }
    }

    @Override
    public void init_loop() {
        telemetry.addLine("【步驟 2】零點校正與驅動方向驗證（請先架空車體）");
        telemetry.addLine("按 START 後：不按鍵=讀 Offset｜按住 B=對齊正前｜按住 A=正前低速驅動");
        telemetry.update();
    }

    @Override
    public void loop() {
        for (LynxModule hub : lynxModules) {
            hub.clearBulkCache();
        }

        boolean holdDrive = gamepad1.a;
        boolean holdAlign = gamepad1.b;

        if (holdDrive) {
            telemetry.addLine("【驗證中】按住 A：4 輪對齊正前並低速驅動 (0.22) — 確認 4 輪都朝前推進！");
        } else if (holdAlign) {
            telemetry.addLine("【對齊中】按住 B：4 輪自動對齊車頭正前 0°（不驅動）");
        } else {
            telemetry.addLine("【放鬆讀值】用直尺擺正 4 輪朝正前，抄下下方建議值填入 Math.toRadians(...)");
            telemetry.addLine("提示：俯視逆時針轉輪若 raw 增加 -> encoderReversed=true，反之 false");
        }

        // Pedro 車頭正前方在 wheel-space 為 +PI/2 (90°)
        double forwardWheelTheta = Math.PI / 2.0;

        for (int i = 0; i < 4; i++) {
            if (holdDrive) {
                pods[i].move(forwardWheelTheta, TEST_DRIVE_POWER, false);
            } else if (holdAlign) {
                pods[i].move(forwardWheelTheta, 0.0, false);
            } else {
                pods[i].setServoPower(0.0);
                pods[i].setMotorPower(0.0);
            }

            boolean encRev = configs[i].encoderReversed.get();
            double rawDeg = norm360(Math.toDegrees(pods[i].getRawAngleRad()));
            double recommendedOffsetDeg = encRev ? norm360(rawDeg - 180.0) : rawDeg;
            double bodyDeg = encAngleToBodyDeg(Angle.normalize(pods[i].getAngle()), encRev);

            String line = String.format(Locale.US,
                    "raw=%6.2f° | 建議Offset=%6.2f° | 車體角=%+6.1f° | encRev=%s",
                    rawDeg, recommendedOffsetDeg, bodyDeg, encRev ? "T" : "F");
            telemetry.addData(labels[i], line);

            panelsTelemetry.addData(labels[i] + "_rawDeg", rawDeg);
            panelsTelemetry.addData(labels[i] + "_recommendedOffsetDeg", recommendedOffsetDeg);
            panelsTelemetry.addData(labels[i] + "_bodyDeg", bodyDeg);
        }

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

    private static double norm360(double deg) {
        return ((deg % 360.0) + 360.0) % 360.0;
    }

    private static double encAngleToBodyDeg(double actualEncRad, boolean encRev) {
        double u = Angle.normalize(actualEncRad - Math.PI / 2.0);
        double wheelTheta = encRev ? u : Angle.normalize(2.0 * Math.PI - u);
        return Math.toDegrees(Angle.normalizeSigned(wheelTheta - Math.PI / 2.0));
    }
}
