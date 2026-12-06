# Pedro Pathing Swerve Bridge (`pedro/swerveBridge`)

本套件負責將自研同軸舵輪底盤（`org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem`）橋接至 **Pedro Pathing 3.0.2** 的 `com.pedropathing.drivetrain.Drivetrain` 介面，使 `Follower`、`Foresight`、`ManualDrive` 與 `Tuning` 皆可直接使用自研的 Swerve 運動學、模組控制與安全保護機制，而無須依賴 Pedro 內建的 `CoaxialPod`。

---

## 架構關聯

```text
Pedro Follower / Foresight / ManualDrive / Tuning
        │  (DrivePowers: forward, strafe, turn ∈ [-1, 1])
        ▼
pedro/swerveBridge/Swerve.java        ← 實作 com.pedropathing.drivetrain.Drivetrain
        │  (vx, vy [m/s], omega [rad/s])
        ▼
swerve/SwerveSubsystem.java           ← SwerveDriveKinematics 反運動學、全車故障鎖停
        │  (4× SwerveModuleState: speed, angle)
        ▼
swerve/SwerveModule.java (FL/FR/BL/BR) ← 最短路徑 optimize、轉向 PID+kS、餘弦補償、Encoder 健檢
```

相關設定與調參檔案：
- **`pedro/SwerveConstants.java`**：底盤尺寸、馬達/伺服/類比編碼器名稱與反向、各輪類比 min/max 電壓、fallback offset、`PinpointConfig`、`ForesightConfig`，以及工廠方法 `createSwerve()` / `create()`。
- **`swerve/SwerveTuning.java`**：標記 `@Configurable`，可於 FullPanels 網頁端即時調整轉向 PID（`turnP/I/D`、`turnStaticOutput`、`turnDeadbandDeg`、`turnMaxOutput`）、餘弦補償與驅動 PID。
- **`pedro/swerve/_0_...` ～ `_7_...`**：分步診斷與調適 OpMode（Group: `Swerve Diagnostics`）。

---

## 座標系與單位對應

Pedro Pathing 3.0.2 的 `DrivePowers` 與 `SwerveSubsystem` 採用的機器人座標慣例 **1:1 一致（無須翻轉正負號）**：

| 軸向 | Pedro `DrivePowers` | `SwerveSubsystem` 物理速度 | 正方向定義 |
| :--- | :--- | :--- | :--- |
| 前進 / 後退 | `powers.forward()` | `vx = forward * kPhysicalMaxSpeedMetersPerSecond` | 車頭前方 (`+X`) |
| 左右平移 | `powers.strafe()` | `vy = strafe * kPhysicalMaxSpeedMetersPerSecond` | 車體左側 (`+Y`) |
| 原地旋轉 | `powers.turn()` | `omega = turn * kPhysicalMaxAngularSpeedRadiansPerSecond` | 俯視逆時針 (`+CCW`) |

四顆舵輪於底盤的模組位置順序固定為 **`FL, FR, BL, BR`**：
- `FL`: `(+kWheelBaseMeters / 2, +kTrackWidthMeters / 2)`
- `FR`: `(+kWheelBaseMeters / 2, -kTrackWidthMeters / 2)`
- `BL`: `(-kWheelBaseMeters / 2, +kTrackWidthMeters / 2)`
- `BR`: `(-kWheelBaseMeters / 2, -kTrackWidthMeters / 2)`

---

## `Swerve.java` 實作重點

1. **停用 Control Hub IMU**：建構子以 `new SwerveSubsystem(hardwareMap, false)` 建立底盤，因為 Pedro Pathing 已使用 `PinpointLocalizer` 提供場地航向，避免與 Control Hub 內建 IMU 混用。
2. **`drive(DrivePowers, boolean manual)`**：
   - `manual = true` 時切換驅動馬達為 `BRAKE`，自動追蹤時切換為 `FLOAT`（並做狀態快取，避免每迴圈重複發送硬體設定指令）。
   - 每次呼叫會執行一次 `subsystem.periodic()` 刷新四顆類比絕對編碼器與故障狀態，再將 `(vx, vy, omega)` 傳給 `subsystem.driveRobotRelative(...)`。
   - 當指令為零時，`SwerveSubsystem` 會維持當前輪角不動（避免 `atan2(0, 0)` 造成四輪歸零甩動）。
3. **`maxScaling(DrivePowers current, DrivePowers delta)`**：
   - 依照四顆輪子的運動學向量解二次方程式 $|a + t \cdot b|^2 = 1$，回傳最大縮放係數 $\lambda \in [0, 1]$，供 Pedro `Foresight` 演算法進行飽和縮放。
4. **`interpolateVelocity(xRadius, yRadius, theta)`**：
   - 以橢圓模型插值各方向最大可達速度，符合全向 Swerve 底盤特性。
5. **`stop()` / `stop(boolean brake)`**：
   - 設定驅動馬達 `BRAKE` / `FLOAT` 並將四顆舵輪的驅動與轉向輸出全數歸零。
6. **`debug()`**：
   - 回傳整車指令狀態（`forward`、`strafe`、`turn`、`ready`、`hasFault`）與四輪詳細資訊（`leftFront`、`rightFront`、`leftBack`、`rightBack` 各自的 `rawAngleRad`、`rawAngleDeg`、`angleAfterOffsetDeg`、`targetAngleDeg`、`turningErrorDeg`、`turningOutput`、`driveOutput`、`voltage`、`state`、`invalidSamples`）。

---

## 使用方式

### 在程式中建立底盤 / Follower

`SwerveConstants.java` 已直接串接本橋接類別：

```java
// 僅建立 Pedro Drivetrain
Drivetrain drivetrain = SwerveConstants.createSwerve(hardwareMap);

// 建立完整 Pedro Follower（Pinpoint + swerveBridge.Swerve + Foresight）
Follower follower = SwerveConstants.create(hardwareMap);
```

若需要存取底層 `SwerveSubsystem`（例如讀取模組故障狀態或直接操作 X-Lock），可由 `Swerve.getSubsystem()` 取得。

---

## Swerve 調適流程（`pedro/swerve/`）

請依序在 **架空車體**（除最後落地驗證與自動調參外）執行 `Swerve Diagnostics` 群組中的 OpMode：

1. **`_0_Swerve Kinematics Self Test`**：純數學驗證四輪順序、平移／旋轉目標角與速度正規化（不驅動硬體）。
2. **`_1_Swerve Encoder Reader`**：確認四顆編碼器狀態皆為 `OK`，電壓穩定且跨 0°/360° 不觸發 `FAULT`。
3. **`_2_Swerve Analog Min Max Tuner`**：手轉各輪數圈，將四輪量到的 `min` / `max` 電壓填入 `SwerveConstants.DriveConstants`。
4. **`_3_Swerve Encoder Direction Test`**：俯視逆時針手轉輪子，確認 `delta` 為正；若相反，調整 `kSteeringSensorsMirrored` 或個別模組的 `AnalogReversed` / `TurningServoReversed`。
5. **`_4_Swerve Auto Set Offset`**：將四顆輪子手動對準正前方，按 **`A`** 儲存零點偏移至 Robot Controller 的 `SharedPreferences`（重開機仍保留，無須重編譯）；按 `X` 可清除並退回 fallback。
6. **`_5_Swerve Gear Ratio 1 Verifier`**：手轉單顆輪子整整一圈，確認累積角度接近 `±360°`。
7. **`_7_Swerve AutoTune PID` / `_7_Swerve Turning PID Test`**：搭配 FullPanels 的 **`SwerveTuning`** 即時調整 `turnP`、`turnI`、`turnD`、`turnStaticOutput`、`turnDeadbandDeg`，確認穩定後寫回 `SwerveConstants.ModuleConstants`。
8. **Pedro 定位與路徑調適（`pedro/Tuning.java`）**：執行 `pinpointTuner`、`SwerveForesightTuner` 與 `SwerveTest`。

---

## 常見問題排查

- **車子完全不動、馬達與伺服輸出皆為 0**：檢查 `debug()` 中的 `hasFault` 或執行 `_1_Swerve Encoder Reader`。只要任一顆類比編碼器處於 `WAITING_FOR_FIRST_VALID_READ` 或 `FAULT`（連續 3 次讀值超出 `min/max ± 0.02V` 或單圈跳動超過 45°），`SwerveSubsystem` 會鎖停整台底盤以策安全。
- **轉向伺服上電後失控亂轉**：檢查該模組的 `k...TurningServoReversed` 與 `k...AnalogReversed` 是否方向一致（同為 `true` 或同為 `false`）。
- **輪子在小誤差附近卡住或來回抖動**：在 Panels `SwerveTuning` 調整 `turnStaticOutput`（靜摩擦前饋，通常 `0.02 ~ 0.08`）與 `turnDeadbandDeg`（預設 `1.0°`）。
- **重新部署後輪子方向不對**：若修改過 `kSteeringSensorsMirrored`，需重跑 `_4_Swerve Auto Set Offset` 覆寫 `SharedPreferences` 內的舊偏移值。
