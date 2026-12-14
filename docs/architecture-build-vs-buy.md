# 業界機器手臂軟體開發架構：自研核心 (Build) vs 現成套件 (Buy / OSS)

本文件以實際工業自動化（如半導體搬運、3C 組裝、倉儲揀選）與協作型機械手臂團隊的軟體分工為基準，說明本專案 **Axiom Arm Cell** 的 **9 層系統架構** 為何採用現成開源套件，或為何必須軟體自研，以及從純模擬跨向真實產線（Sim-to-Real）所需補齊的外部感測器與安全迴路。

---

## 1. 系統架構圖（Windows 數位孿生 + WSL2 ROS 2 + HIL 感測器迴路）

```mermaid
flowchart LR
    subgraph WIN["Windows 端：自研數位孿生、高頻核心與 HIL 感測層 (Rust + Axiom Engine)"]
        HMI["虛擬示教器 HMI + 內嵌 RGB-D 視窗\n(egui Teach Pendant / Cycle Time / Event Log)\n★ 軟體自研"]
        RENDER["3D 數位孿生渲染\n(Axiom wgpu PBR + FANUC STL + 3D Reticle)\n★ 軟體自研"]
        SAFETY["獨立安全監控器 120Hz (Defense-in-Depth)\n(整條軌跡/關節硬攔截 · 虛擬圍籬 · 奇異點 w(q) · Cat-1 E-Stop)\n★ 軟體自研"]
        KIN["即時運動學核心\n(FK / Jacobian / Adaptive DLS-IK / Quintic S-Curve)\n★ 軟體自研"]
        FSM_L["本地 Pick & Place FSM\n(離線備援 · SE(2) 視覺抓取 · 確定性 CI)\n★ 軟體自研"]
        HIL["外部感測器與 Safety PLC HIL 抽象層\n(RGB-D 針孔反投影/手眼外參 · 6軸 F/T · 電爪電流 · 光柵 STO · 料盤 DI)\n★ 硬體選配 + 自研整合"]
        TCP_C["非同步 TCP JSONL Client\n(單格覆寫信箱 + 離散事件通道 + Z-up <-> Y-up)\n★ 軟體自研"]
    end

    subgraph WSL["WSL2 端：業界標準 ROS 2 Humble 堆疊 + 自研任務橋接"]
        BRIDGE["arm_cell_bridge 節點\n(單一搶占派發器 · /compute_ik 最近分支 · J6 解纏繞 · 感測話題發布)\n★ 軟體自研"]
        MOVEIT["MoveIt 2 (move_group)\nPilz PTP/LIN + OMPL AnytimePathShortening + FCL\n● 現成套件 (OSS)"]
        CTRL["ros2_control\njoint_trajectory_controller + joint_state_broadcaster\n● 現成套件 (OSS)"]
        TF["URDF / SRDF / robot_state_publisher / tf2\n● 現成套件 (OSS)"]
        HAL["Hardware Interface\nMock GenericSystem <-> 真機 EtherCAT / 原廠 Driver\n● 標準介面抽換"]
    end

    HMI --> KIN
    HMI --> FSM_L
    HIL -->|"視覺 (X,Y,Z,θ) / 夾持驗證"| FSM_L
    HIL -->|"光柵 STO / F/T 過載"| SAFETY
    KIN --> SAFETY
    FSM_L --> KIN
    SAFETY --> RENDER
    HIL --> HMI
    HMI <--> TCP_C
    HIL -->|"15Hz 感測遙測"| TCP_C
    TCP_C <-->|"TCP JSONL 127.0.0.1:9100"| BRIDGE
    BRIDGE -->|"MoveGroup / /compute_ik\n/collision_object"| MOVEIT
    MOVEIT -->|"FollowJointTrajectory"| CTRL
    CTRL <--> HAL
    CTRL -->|"/joint_states (100Hz)"| TF
    CTRL -->|"/joint_states"| BRIDGE
```

---

## 2. 九層架構對照表（自研 vs 現成套件）

| # | 軟體分層 | 業界標準分類 | 本專案實作 | 為何這樣分工（工程考量） |
|---|---|---|---|---|
| 1 | **通訊中介層 (Middleware / IPC)** | **現成套件 (OSS)** | ROS 2 Humble (DDS Topics / Services / Actions) | 跨行程通訊、探索、QoS 屬於基礎建設，重寫沒有產品價值，直接採用 ROS 2 / DDS 標準。 |
| 2 | **機器人描述與座標樹 (Model & TF)** | **現成套件 (OSS)** | `fanuc.urdf` / `fanuc.srdf` / `robot_state_publisher` / `tf2_ros` | URDF/Xacro 與 TF2 是全業界通用交換格式，方便對接 CAD 匯出、模擬器與視覺相機手眼標定。 |
| 3 | **通用運動規劃與碰撞檢測 (Motion Planning)** | **現成套件 (OSS)** | **MoveIt 2**（`Pilz PTP/LIN`、`OMPL AnytimePathShortening`、`FCL`、`KDL`） | 高維度自由空間避障採樣、FCL 幾何碰撞檢查、工業直線插補極度複雜，直接採用 MoveIt 2 並在外部封裝多初值 `/compute_ik` 與路徑約束。 |
| 4 | **控制器框架與硬體抽象 (Control HAL)** | **現成套件 (OSS)** | **`ros2_control`**（`controller_manager`、`joint_trajectory_controller`、`joint_state_broadcaster`） | **Sim-to-Real 關鍵邊界**：上層只認標準 `FollowJointTrajectory` 與 `/joint_states`。換真機（UR / FANUC / TM / EtherCAT）只需抽換 Hardware Plugin，上層零改動。 |
| 5 | **高頻即時運動學與伺服核心 (Real-Time Servo Core)** | **★ 軟體自研** | [`crates/arm-kinematics`](../crates/arm-kinematics)（FK、幾何 Jacobian、Yoshikawa 操作度、自適應 DLS-IK、五次多項式 S-Curve） | MoveIt 2 規劃延遲高且具隨機性（數十 ms），無法滿足 120Hz–1kHz 示教微調與視覺伺服。自研確定性 Rust 數學核心確保無抖動、低延遲且防奇異點暴衝。 |
| 6 | **獨立安全監控與硬攔截層 (Safety Supervisor)** | **★ 軟體自研** | [`crates/arm-kinematics/src/safety.rs`](../crates/arm-kinematics/src/safety.rs) | 符合 **Defense-in-Depth（ISO 10218 / 15066）** 思維：不能把安全全押在規劃器上。獨立 120Hz 層在規劃前與直接示教時**硬攔截**穿牆、穿桌、超出虛擬圍籬之指令，並實作不可繞過的 Cat-1 急停鎖存（支援 `Space` 快捷鍵與 Safety PLC STO 聯動）。 |
| 7 | **產線任務編排與異常恢復 (Task Orchestration / FSM)** | **★ 軟體自研** | [`crates/arm-plugin/src/workcell.rs`](../crates/arm-plugin/src/workcell.rs) & [`bridge_node.py`](../ros2_ws/src/arm_cell_bridge/arm_cell_bridge/bridge_node.py) | MoveIt 只懂「從 A 走到 B」，不懂「相機鎖定隨機偏轉工件 `(X,Y,Z,θ)` → 上方預備點旋轉 `J6` 對齊 → Pilz LIN 下降 → 電爪行程／電流夾持驗證 → 跨牆避障與擺正 → 連續循環節拍統計與異常中止」。這正是應用軟體的核心護城河。 |
| 8 | **數位孿生 HMI 與跨平台橋接 (Digital Twin & Bridge)** | **★ 軟體自研** | [`crates/arm-plugin`](../crates/arm-plugin)（Axiom Engine Plugin + `egui` 示教器 + 內嵌 RGB-D 視窗 + TCP JSONL Bridge） | 工廠產線不會給作業員開 RViz2。自研客製化示教器整合 E-Stop、內嵌相機畫面、Event Log、Cycle Time 與 3D 互動；橋接層負責非同步單格覆寫信箱、斷線重連與 **ROS 2 Z-up ↔ 遊戲引擎 Y-up** 剛體座標轉換。 |
| 9 | **外部感測器與硬體安全迴路 (HIL Sensors & Safety PLC)** | **硬體選配 + ★ 自研整合** | [`crates/arm-kinematics/src/sensors.rs`](../crates/arm-kinematics/src/sensors.rs) + ROS 2 感測器話題 | 真實手臂本體只有馬達編碼器，無法得知外部物件位置、是否夾空與人員闖入。本層整合 RGB-D 視覺手眼轉換、電爪電流回授、6 軸 F/T 碰撞監控、安全光柵 STO 與光電料盤 DI，並提供即時故障注入。 |

---

## 3. 不同類型公司的邊界差異（面試加分觀點）

面試時若被問到「哪些要自研、哪些用現成」，可補充**公司定位不同，邊界也會移動**：

1. **自動化系統整合商 / 應用機器人公司（半導體、物流、餐飲、醫療）**：
   - **現成**：ROS 2 + MoveIt 2 + `ros2_control` + 原廠手臂 Driver + 相機／F/T 驅動套件（如 `realsense2_camera`）。
   - **自研**：視覺定位與手眼標定（Eye-to-Hand / Eye-in-Hand）、任務狀態機／行為樹（BT/FSM）、動態場景碰撞管理、產線 MES/PLC 交握、安全監控與操作員 HMI。
2. **機械手臂本體廠 / OEM（FANUC、UR、達明、台達）**：
   - 除了上述自研項目外，還會**進一步自研**即時 RTOS（1 kHz+）關節伺服控制、動力學前饋補償（重力／摩擦力／科氏力矩）、解析逆向運動學（Closed-form Analytical IK，徹底消除數值 IK 多解跳變）與安全認證 PLC 韌體。

---

## 4. 關鍵工程設計細節（面試技術深挖點）

### 4.1 座標系轉換（ROS 2 Z-up ↔ Axiom Y-up）
- ROS 2 / URDF 採用右手系 **Z-up**（$+X$ 往前、$+Y$ 往左、$+Z$ 往上）；遊戲引擎 Axiom 採用右手系 **Y-up**。
- 本專案在 [`model.rs`](../crates/arm-kinematics/src/model.rs) 中以單一剛體純旋轉 $R_x(-\frac{\pi}{2})$（行列式 $\det = +1$）做邊界轉換：
  $$(x_{\text{ax}}, y_{\text{ax}}, z_{\text{ax}}) = (x_{\text{ros}}, \; z_{\text{ros}} + h_{\text{base}}, \; -y_{\text{ros}})$$
- 所有運動學、URDF、STL 網格、安全圍籬與 MoveIt 2 均維持在 **ROS 2 `base_link` Z-up** 單一真相來源（Single Source of Truth），只在渲染與 3D 滑鼠射線反投時做一次可逆變換，徹底避免手性翻轉與法線錯誤。

### 4.2 頂置 RGB-D 相機針孔反投影與 Eye-to-Hand 手眼轉換
- 在 [`sensors.rs`](../crates/arm-kinematics/src/sensors.rs) 中實作完整針孔相機幾何模型（`640×480`、`fx = fy = 520`、`cx = 320`、`cy = 240`，安裝於 `CAMERA_POS_ROS = (0.80, 0.0, 1.62) m`）：
  1. **影像分割與對齊深度／角度取樣**：由 RGB-D 偵測出質心像素 $(u, v)$、對齊深度 $d = Z_c$ 與平面主軸旋轉角 $\theta$（含逼真像素／深度 $\sigma \approx 1.5\text{ mm}$ 與角度 $\sigma \approx 0.8^\circ$ 量測雜訊）。
  2. **針孔內參反投影 ($K^{-1}$)**：還原至相機光學座標系 `camera_color_optical_frame`：
     $$P_{\text{cam}} = \begin{bmatrix} \frac{(u - c_x)\, d}{f_x} \\ \frac{(v - c_y)\, d}{f_y} \\ d \end{bmatrix}$$
  3. **Eye-to-Hand 手眼外參 ($T^{\text{base}}_{\text{cam}}$)**：透過標定矩陣（旋轉矩陣行列式 $\det(R) = +1$）轉換回手臂基座 `base_link`：
     $$P_{\text{base}} = R^{\text{base}}_{\text{cam}} P_{\text{cam}} + t_{\text{cam}}$$
  4. **遮擋偵測與深度障礙分割**：以射線—膠囊距離即時檢查腕部／電爪是否遮擋頂置視線（遮擋時切換為 `OCCL 遮擋保持`）；將高於桌面的深度區域（`d < 1.05 m`）自動投影為 MoveIt `PlanningScene` 碰撞體。

### 4.3 奇異點防護、無繞圈選解與硬安全攔截
- **奇異點防護**：[`kinematics.rs`](../crates/arm-kinematics/src/kinematics.rs) 解析計算 $6\times 6$ 幾何 Jacobian $J(q)$ 與 Yoshikawa 操作度 $w(q) = |\det(J)|$，並於 $w(q) < 0.04$ 時動態調高 Levenberg-Marquardt 阻尼 $\lambda(w)$ 防止暴衝。
- **消除 MoveIt 2 無謂大繞圈**：[`bridge_node.py`](../ros2_ws/src/arm_cell_bridge/arm_cell_bridge/bridge_node.py) 先呼叫 `/compute_ik` 多初值選解、懲罰翻腕分支 (`|J4| > 1.5`)、將 `J6` 依當前角度做 $\bmod\, 2\pi$ 解纏繞後以確定性 `Pilz PTP` 執行；跨牆時走最小越牆頂點，僅在阻擋時退回 `OMPL AnytimePathShortening`。
- **獨立安全硬攔截**：[`safety.rs`](../crates/arm-kinematics/src/safety.rs) 的 `trajectory_is_safe()` 與 `check_pose_reason()` 會在執行前驗證整條軌跡與關節示教目標，**直接拒絕**會穿過障礙隔板、工作台安全平面或虛擬圍籬的指令（並於 3D 顯示紅色攔截圈與事件日誌）。

### 4.4 非阻塞跨行程架構與確定性 CI 驗證
- WSL2 TCP 橋接跑在獨立背景執行緒，將高頻 `/joint_states` 與軌跡預覽置於「單格覆寫信箱」，將 `task_progress` / `task_done` / `workpiece_grasp` 置於「無遺漏離散事件通道」，徹底解決 Windows 視窗失焦（Alt-Tab）造成的佇列堆積與不同步問題。
- 所有控制指令皆註冊為 Axiom 標準 Capability Action（`arm.randomize_workpieces`、`arm.run_task`、`arm.set_sensor_fault`、`arm.move_pose`、`arm.estop`、`arm.inspect` 等），支援**無 GPU 環境的確定性自動化回歸測試**（`cargo test -p arm-plugin`）。

---

## 5. Sim-to-Real 外部感測器與硬體安全迴路（HIL 模擬整合）

純 6 軸手臂本體（馬達絕對式編碼器）只知道各軸角度與透過 FK 算出的 TCP 位姿，**不足以知道**工件即時座標與偏轉角、是否夾空、動態人員闖入與接觸力。本專案在 [`crates/arm-kinematics/src/sensors.rs`](../crates/arm-kinematics/src/sensors.rs) 與 3D 工作站中完整導入對應的 **HIL 感測器與故障注入測試**：

| 感測器／硬體設備 | 解決的真機盲點 | Demo 中的實作與 3D / HMI / ROS 2 呈現 | 可於「感測器 HIL」分頁注入的實境故障 |
|---|---|---|---|
| **頂置 RGB-D 視覺相機**（Eye-to-Hand 標定） | 隨機擺放工件的 $(X, Y, Z, \theta)$ 位姿、動態障礙深度掃描 | 龍門支架上的立體相機 + 右側頂部內嵌 640×480 RGB / Depth / Mask 視窗 + 4 步驟數學拆解；取料採含雜訊與遮擋保持的視覺估計值；同步發布 `/camera/detected_workpieces` (`PoseArray`) | **相機離線／遮蔽**：視窗顯示 `NO SIGNAL`，FSM（含連續循環下一輪）立即拒絕盲抓並回報 `VISION FAULT` |
| **伺服電爪位置＋電流回授** | 確認是否真的夾到工件、搬運途中是否滑脫 | 即時回報行程（夾持時停在 `68mm`）與馬達電流（`1.45A`），取代純時間延遲假設 | **夾空／工件滑脫**：行程掉至 `0mm`、電流低於門檻，立即觸發 `GRASP FAULT` 中止搬運（且落料不會穿進隔板） |
| **末端 6 軸力／力矩感測器（F/T）** | 桌面高度公差、接觸力偵測與碰撞過載保護 | 裝載於 `tool0` 的金屬 F/T 環＋3D 力向量＋即時 `Fz` 波形；載重 `-4.2N`、慣性力與接觸反力；發布 `/ft_sensor/wrench` (`WrenchStamped`) | **碰撞過載 (>25N)**：立刻觸發 Safety PLC STO 急停 |
| **安全光柵 + Safety PLC (STO)** | 符合 ISO 10218/13849 的硬體獨立人身防護 | 工作台前方雙柱安全光柵與 6 道紅／綠光束；發布 `/safety_plc/status` | **人員闖入光柵**：光束轉紅並立刻切斷 STO 鎖死雙端控制 |
| **6 通道光電料盤／輸送帶感測（DI）** | 結構化上下料盤有無檢知、輸送帶進料／追蹤區／出料閘門檢知 | 入料／出料盤 6 顆 3D 實體光電 LED + 面板 `I1..I3 / O1..O3` 狀態燈（輸送帶模式自動切為進料／追蹤區／出口閘門） | 隨工件搬運、輸送帶滑移與放置即時亮滅 |
| **輸送帶增量型旋轉編碼器（Encoder）** | 移動輸送帶即時線速度與位移量測（視覺—編碼器融合動態追蹤） | 3D 輸送帶馬達＋編碼器模組、右上角 RGB-D 相機追蹤公式 `X(t)=X0+ΔEnc`、ROS 2 `/conveyor/status` 話題 | 觸發 **安全光柵 STO / `Space` 急停** 時，Safety PLC 同步切斷輸送帶馬達電源（`speed_mps = 0`） |
