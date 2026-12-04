# FTC BIOBUZZ (2026-2027) Robot Controller

本專案是基於 **FTC SDK 12.0.0 (BIOBUZZ 2026-2027)** 建立的機器人控制程式庫，整合了 **Pedro Pathing 3.0.2**（Foresight 路徑追蹤演算法與 goBILDA Pinpoint 定位）、**FullPanels 1.0.20**（即時調參與遙測介面），以及自研的全域子系統框架（`OpObject` / `OpBehavior`）與非阻塞式鏈式狀態機（`StateMachine`）。

---

## 目錄

- [環境需求與核心依賴](#環境需求與核心依賴)
- [專案結構](#專案結構)
- [核心架構](#核心架構)
- [子系統總覽](#子系統總覽)
- [硬體配置對照表](#硬體配置對照表)
- [TeleOp 操作說明](#teleop-操作說明)
- [Autonomous 開發指南](#autonomous-開發指南)
- [調校流程與工具](#調校流程與工具)
- [設定與即時調參 (`Config.java`)](#設定與即時調參-configjava)

---

## 環境需求與核心依賴

- **IDE**：Android Studio Narwhal 3 Feature Drop 或更新版本
- **主要套件版本**（定義於 `build.dependencies.gradle`）：
  | 套件 | 版本 | 用途 |
  | :--- | :--- | :--- |
  | `org.firstinspires.ftc:*` | `12.0.0` | FTC 官方 SDK（BIOBUZZ 賽季） |
  | `com.pedropathing:revhub` | `3.0.2` | Swerve / Mecanum 底盤、Pinpoint 定位、Foresight 路徑追蹤 |
  | `com.pedropathing:tuning` | `1.0.3` | Pedro Pathing 自動調校程序 |
  | `com.bylazar:fullpanels` | `1.0.20` | Panels 網頁即時遙測與 `@Configurable` 參數調整 |

---

## 專案結構

核心程式碼位於 `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`：

```text
teamcode/
├── arch/                        # 核心框架層
│   ├── op/
│   │   ├── OpObject.java        # 繼承 FTC OpMode，自動掃描並管理全域子系統生命週期
│   │   ├── OpBehavior.java      # 子系統／行為模組基底類別
│   │   └── behavior/
│   │       ├── GenericBehavior.java
│   │       └── statemachine/    # 鏈式非阻塞狀態機 (StateMachine, StateObject, WaitForMillisecond)
│   └── utils/
│       ├── Debug.java           # 全域 Telemetry 封裝
│       └── PIDFController.java  # 通用 PIDF 控制器
├── config/                      # 全域參數、座標與路徑設定
│   ├── Config.java              # @Configurable 硬體名稱、子系統開關、PIDF 與機構參數
│   ├── PoseConfig.java          # 場地關鍵座標（起始點、目標點、停靠點、Flower 點位）
│   ├── PathConfig.java          # 預設路徑定義
│   └── util/                    # MotorConfig, ServoConfig, TurretConfig
├── opmode/                      # 比賽用 OpMode
│   ├── ManualControl.java       # TeleOp 主程式
│   ├── auto/
│   │   └── ExampleAuto.java     # Autonomous 範例
│   └── util/
│       ├── AutoBase.java        # Autonomous 共用基底類別
│       └── OpModeStorage.java   # 跨 OpMode 共用資料（紅/藍隊別、Auto 結束位姿）
├── pedro/                       # Pedro Pathing 設定與調校工具
│   ├── SwerveConstants.java     # 同軸 Swerve 底盤與 Pinpoint / Foresight 參數
│   ├── MecanumConstants.java    # Mecanum 底盤與 Pinpoint / Foresight 參數
│   ├── Tuning.java              # @Tuner 調校入口
│   ├── procedures/              # Pedro 內建各式 Localizer / Foresight 調校程序
│   └── swerve/                  # Swerve 專用分步調校 OpMode（步驟 1~4 與定位測試）
├── state/                       # 狀態機專用動作節點
│   ├── Follow.java              # 追蹤指定 Path
│   ├── To.java                  # 動態產生直線或貝茲曲線移動至目標 Pose
│   ├── IntakeMode.java          # 切換 Intake 模式
│   └── Wait4Ball.java           # 等待球體感測狀態（TODO）
├── subsystem/                   # 機器人全域子系統（單例 + 自動註冊）
│   ├── Drivetrain.java          # 底盤與 Follower 管理
│   ├── AimTarget.java           # 自動目標選擇與瞄準幾何計算
│   ├── Turret.java              # 砲台伺服馬達自動追蹤
│   ├── Flywheel.java            # 飛輪轉速 PIDF 控制與距離查表
│   └── Intake.java              # 雙馬達進球／射球控制
└── test/                        # 機構專用 Panels 調校 OpMode
    ├── FlywheelPIDFTuner.java   # 飛輪 PIDF 即時調校
    └── TurretCenterTuner.java   # 砲台中心點位置校正
```

---

## 核心架構

### 1. 全域子系統生命週期 (`OpObject` & `OpBehavior`)
所有正式 OpMode 皆繼承自 `OpObject`（其本身繼承 FTC `OpMode`）：
- **自動掃描註冊**：`OpObject` 會在載入時掃描 `org.firstinspires.ftc.teamcode` 套件中所有非抽象的 `OpBehavior` 子類別，觸發其 `static` 區塊呼叫 `OpObject.RegisterGlobalBehavior(...)`。
- **統一排程**：在 `init()`、`start()`、`loop()`、`stop()` 階段自動同步驅動所有已註冊的全域與區域 `OpBehavior`，開發 OpMode 時無須重複撰寫各子系統的初始化與更新程式碼。

### 2. 鏈式狀態機 (`StateMachine` & `StateObject`)
- 透過 `stateA.Then(stateB, stateC)` 可在 `stateA` 完成後同時觸發多個後續狀態（支援分岔與串接）。
- 每個 `StateObject` 支援自訂：
    - `loopIntervalMsec`：迴圈更新間隔（預設 `20 ms`）
    - `timeoutMsec`：逾時保護時間（`-1` 表示不限時）
    - `isNormalTimeout`：逾時後視為正常完成（繼續下一狀態）或中斷（不觸發後續狀態）

---

## 子系統總覽

| 子系統 | 職責說明 |
| :--- | :--- |
| **`Drivetrain`** | 依 `Config.driveMode` 建立 `Swerve` 或 `Mecanum` 的 Pedro `Follower`（皆搭配 goBILDA Pinpoint 定位與 Foresight 演算法），並於每次 `Loop()` 自動呼叫 `follower.update()`。 |
| **`AimTarget`** | 依 `OpModeStorage.team`（Blue / Red）與機器人當前 Y 座標動態決定瞄準目標點，並將砲台安裝偏移（`TURRET_OFFSET_X`, `TURRET_OFFSET_Y`）納入計算，提供 `distance()`（英吋）與相對車頭的瞄準角 `turretTheta()`（弧度）。 |
| **`Turret`** | 持續讀取 `AimTarget.turretTheta()` 並轉換為伺服馬達位置。內建 `resolveServoPosition()`，同時評估 $\theta$ 與 $\theta \pm 360^\circ$ 等價角，優先選擇離當前位置最近的合法解，避免邊界抖動並支援跨圈對準。 |
| **`Flywheel`** | 使用 `RUN_USING_ENCODER` 搭配 `Config.flywheelPIDF` 進行閉迴路速度控制。預設透過距離-轉速線性插值表（`DIST_TABLE` / `RPM_TABLE`）動態計算目標 RPM；若 `Config.targetRPM != 0` 則進入固定轉速測試模式。停止時以 `setPower(0)` 搭配 `FLOAT` 自然滑行。 |
| **`Intake`** | 控制 `intake 1` 與 `intake 2` 兩顆馬達，提供四種模式：`IDLE`（0.4 / 0）、`INTAKE`（1.0 / -0.5）、`SHOOT`（1.0 / 1.0）、`OUT`（-1.0 / 0.5）。 |
| **`Debug`** | 封裝 FTC `Telemetry`，可於任意類別透過 `Debug.Log(...)` 或 `Debug.LogIf(...)` 輸出除錯訊息。 |

---

## 硬體配置對照表

請在 Driver Station / Robot Controller 的硬體設定（Robot Configuration）中使用以下名稱：

### Swerve 底盤（預設：`Config.driveMode = DriveMode.Swerve`）
| 模組位置 | 驅動馬達 (`DcMotor`) | 轉向伺服 (`CRServo` / `Servo`) | 類比編碼器 (`AnalogInput`) |
| :--- | :--- | :--- | :--- |
| 左前 (Left Front) | `lf` | `lfTurn` | `lfTurnEncoder` |
| 右前 (Right Front) | `rf` | `rfTurn` | `rfTurnEncoder` |
| 左後 (Left Back) | `lb` | `lbTurn` | `lbTurnEncoder` |
| 右後 (Right Back) | `rb` | `rbTurn` | `rbTurnEncoder` |

### Mecanum 底盤（切換為 `Config.driveMode = DriveMode.Mecanum` 時）
| 位置 | 驅動馬達名稱 | 方向 |
| :--- | :--- | :--- |
| 左前 | `LF` | `REVERSE` |
| 右前 | `RF` | `FORWARD` |
| 左後 | `LB` | `REVERSE` |
| 右後 | `RB` | `FORWARD` |

### 定位與機構硬體
| 裝置類型 | 名稱 | 方向 / 備註 |
| :--- | :--- | :--- |
| goBILDA Pinpoint | `pinpoint` | 4-Bar Odometry Pod，單位為英吋 (`INCH`) |
| 進球馬達 1 | `intake 1` | `FORWARD` |
| 進球馬達 2 | `intake 2` | `FORWARD` |
| 飛輪馬達 | `shooter` | `REVERSE`（`28` ticks/rev，`FLOAT` 模式） |
| 砲台伺服 | `turn` | 搭配 `Config.turretConfig` 齒輪比與行程設定 |

---

## TeleOp 操作說明

OpMode 名稱：**`TeleOp`**（`ManualControl.java`）

啟動時會自動繼承 `OpModeStorage.autonomousEndPose` 作為初始位姿，並依據 `OpModeStorage.team`（Blue = 0°、Red = 180°）設定場地座標基準方向。

| 按鍵（Gamepad 1） | 功能 |
| :--- | :--- |
| **左搖桿 (Left Stick)** | 場地座標（Field-Centric）前後／左右平移 |
| **右搖桿 X 軸 (Right Stick X)** | 車體旋轉（旋轉時自動解除航向鎖定，停止旋轉待角速度低於 `0.15 rad/s` 後自動鎖定新朝向） |
| **`A` (Cross)** | 以當前車頭朝向重置場地座標零點與鎖定角度 |
| **`Y` (Triangle)** | 手動解除航向鎖定（Heading Lock） |
| **`LT` (Left Trigger > 0.5)** | `Intake.Mode.INTAKE`（吸球） |
| **`RT` (Right Trigger > 0.5)** | `Intake.Mode.SHOOT`（送球射擊） |
| **`LB` (Left Bumper)** | `Intake.Mode.OUT`（反轉吐球） |
| **放開上述按鍵** | `Intake.Mode.IDLE`（待機） |

---

## Autonomous 開發指南

所有自動模式建議繼承 `AutoBase`（參考 `opmode/auto/ExampleAuto.java`）：

```java
@Autonomous(name = "Example Auto")
public class ExampleAuto extends AutoBase {

    @Override
    public void setTeam() {
        Red();  // 設定為 Red() 或 Blue()
    }

    @Override
    public StateObject entryState() {
        return new Follow(PathConfig.park());
    }

    @Override
    public StateObject stateChain(StateObject entryState) {
        return entryState
                .Than(new WaitForMillisecond(100), new IntakeMode(Intake.Mode.SHOOT))
                .Than(new IntakeMode(Intake.Mode.IDLE));
    }
}
```

### 常用內建 State
- `new Follow(Path path)`：追蹤預先定義的 Pedro `Path`。
- `new To(Pose target)` / `new To(Pose target, Pose controlPoint)`：從當前位姿即時生成直線或貝茲曲線移動至目標位姿。
- `new IntakeMode(Intake.Mode mode)`：切換進球／射球模式。
- `new WaitForMillisecond(double ms)`：非阻塞延遲指定毫秒。

> **開發備註**：`ExampleAuto` 與 `Wait4Ball` 目前為範本／開發中狀態，正式部署前請確認已加上 `@Autonomous` 註解並檢查 `PathConfig` 與 `AutoBase` 中 `setTeam()` / `stateChain()` 的呼叫流程。

---

## 調校流程與工具

### 1. Swerve 底盤調校（Group: `Pedro Swerve`）
請依序執行以下 OpMode，並將結果填入 `pedro/SwerveConstants.java`：
1. **`1. Swerve Analog Min/Max & ServoDir`**：量測 4 顆轉向編碼器的最小／最大類比電壓並確認伺服轉向。
2. **`2. Swerve Offset & DriveDir Tuner`**：校正各舵輪零點角度偏移 (`angleOffsetRad`) 與驅動馬達方向。
3. **`3. Swerve Turn PIDF Tuner`**：調整舵輪轉向控制器的 PIDF 參數。
4. **`4. Swerve Full Drive & Turn Verify`**：整合測試全向移動與轉向是否正確。
5. **`LocalizationTest`**：確認 Pinpoint 定位座標方向與準確度。

### 2. Pedro Pathing 自動調校 (`pedro/Tuning.java`)
透過 Pedro Pathing Tuning 介面執行 `@Tuner` 程序：
- `pinpointTuner`：Pinpoint 定位偏移校正。
- `SwerveForesightTuner` / `SwerveTest`：Swerve 底盤 Foresight 參數自動調校與測試。
- 若改用 Mecanum 底盤，可取消 `Tuning.java` 中 `mecanumTuner`、`MecanumForesightTuner`、`MecanumTest` 的註解。

### 3. 機構調校（FullPanels）
- **`Flywheel PIDF Tuner (Panels)`**：即時調整飛輪 `kp / ki / kd / kf` 與 `targetRPM`，並透過 Panels 觀察 `currentRPM` 與 `errorRPM`。調校完成後同步至 `Config.flywheelPIDF`。
- **`Turret Center Tuner (Panels)`**：調整 `position` 找出砲台正前方的中心點數值，並填入 `Config.turretConfig.TURRET_CENTER`。

---

## 設定與即時調參 (`Config.java`)

`Config.java` 標記有 `@Configurable`，連線至 FullPanels 後可直接於網頁介面即時修改參數：

- **底盤切換**：`Config.driveMode`（`DriveMode.Swerve` / `DriveMode.Mecanum`）
- **子系統開關**：`isDrivetrainEnable`、`isFlywheelEnable`、`isIntakeEnable`、`isTurretEnable`（方便單獨測試特定機構）
- **TeleOp 航向鎖定 PID**：`teleopHeadingPID`
- **飛輪測試轉速**：`targetRPM`（設為 `0` 時使用距離查表；非 `0` 時強制維持該轉速）
- **砲台幾何參數**：`turretConfig`（限位、齒輪比、伺服角度範圍、中心點、安裝偏移量）
