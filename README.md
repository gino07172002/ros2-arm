# Axiom Arm Cell — 6-DOF 工業機械手臂數位孿生、視覺定位與 ROS 2 / MoveIt 2 展示專案

![Axiom Arm Cell Digital Twin Showcase](docs/images/arm-cell-showcase.png)

以自研 Rust 遊戲引擎 **[Axiom Game Engine](https://github.com/gino07172002/axiom-game-engine)** 作為 3D 數位孿生與虛擬示教器（Virtual Teach Pendant），整合 **WSL2 ROS 2 Humble（MoveIt 2 + `ros2_control`）**、**移動輸送帶動態線追蹤（Dynamic Line Tracking）** 與完整 **HIL 外部感測器迴路** 的 6-DOF 工業機械手臂操作系統（採用真實 **FANUC M-10iA** URDF 運動學參數與 BSD 授權 STL 網格）。

本專案專為機器人軟體工程師／自動化系統整合展示設計，在**程式碼分層、示教器介面與技術文件**中明確區分業界實務上的「**現成套件層（Buy / OSS）**」與「**軟體自研核心（Build In-House）**」，並正面呈現真機落地必備的 **Sim-to-Real 感測器、安全聯鎖、視覺定位與異常處理**。

> - 深度 9 層工業架構與「自研 vs. 現成套件」分析：[`docs/architecture-build-vs-buy.md`](docs/architecture-build-vs-buy.md)
> - 技術簡報／面試 3 分鐘與 8 分鐘現場演示手冊：[`docs/interview-demo-guide.md`](docs/interview-demo-guide.md)

---

## 系統架構（Windows 3D 數位孿生 ↔ WSL2 ROS 2 Humble）

```mermaid
flowchart LR
    subgraph WIN["Windows — Axiom 3D Digital Twin & Virtual Teach Pendant (Rust 120Hz)"]
        UI["egui 虛擬示教器 + 右上內嵌 RGB-D 相機\n(RGB / Depth / Mask · 4步手眼座標推導)"]
        KIN["arm-kinematics (自研核心)\nFK / Jacobian / DLS-IK / S-Curve\nSafetySupervisor / HIL 5大感測器"]
        PLUG["arm-plugin (Axiom Native Plugin)\nPick&Place FSM · Conveyor Tracking\n3D PBR STL 渲染 · Event Log"]
        UI --> PLUG
        KIN --> PLUG
    end

    subgraph WSL["WSL2 Ubuntu 22.04 — ROS 2 Humble (ros2_ws/)"]
        BR["arm_cell_bridge (自研任務編排與橋接)\n預計算7點追蹤IK · BLENDED_ARC 越障\n過期視覺防呆 · 感測器話題發布"]
        MV["MoveIt 2 move_group (現成套件)\n/compute_ik · Pilz PTP/LIN · OMPL\nFCL 碰撞檢測 · PlanningScene"]
        CTRL["ros2_control (現成套件)\njoint_trajectory_controller\njoint_state_broadcaster"]
        BR <--> MV
        MV <--> CTRL
        BR <--> CTRL
    end

    PLUG <== "TCP JSONL :9100\n(JointStates / Plan / RunPickPlace / SensorTelemetry)" ==> BR
```

### 業界實務分層：自研核心（Build）vs. 現成套件（Buy / OSS）

| 層級 | 歸屬 | 本專案對應模組 | 說明 |
|---|---|---|---|
| **URDF / TF2 / 硬體抽象層** | 現成套件 (ROS 2) | `robot_state_publisher`, `ros2_control`, `moveit_resources_fanuc_*` | 標準運動學描述與控制器介面，避免重複造輪 |
| **運動規劃與碰撞檢測** | 現成套件 (MoveIt 2) | `move_group`（Pilz PTP/LIN + OMPL + FCL `PlanningScene`） | 工業點對點／直線插補與 3D 避障 |
| **獨立安全監控與急停聯鎖** | **軟體自研核心** | `crates/arm-kinematics/src/safety.rs` | 120Hz 獨立檢查軟限位、操作度、虛擬圍籬、桌板／障礙牆硬攔截與 Cat-1 STO |
| **手眼視覺定位與動態追蹤** | **軟體自研核心** | `crates/arm-kinematics/src/sensors.rs`, `workcell.rs`, `bridge_node.py` | 針孔反投影 $K^{-1}$ + Eye-to-Hand $T_{\text{base}\leftarrow\text{cam}}$ + 編碼器線追蹤 $X(t)=X_0+\Delta\text{Enc}$ |
| **工作站任務編排 FSM** | **軟體自研核心** | `crates/arm-plugin/src/workcell.rs`, `ros2_ws/.../bridge_node.py` | 9 階段 Pick-and-Place、夾持閉迴路確認、滿盤換盤防撞與搶佔式指令佇列 |
| **3D 數位孿生與虛擬示教器** | **軟體自研核心** | `crates/arm-plugin/src/lib.rs`, `ui_panel.rs`, `meshes.rs` | Axiom Engine 原生 Plugin、PBR STL 渲染、內嵌相機視窗與故障注入介面 |

---

## 核心技術亮點

1. **零侵入整合自研 Rust 遊戲引擎（Axiom Native Plugin）**
   - 透過 `axiom::main_with(installed_registry().with(ArmCellPlugin))` 以外部 crate 註冊系統與動作，完全不修改 Axiom 引擎原始碼。
   - 內建 Binary STL 載入器，以 `wgpu` PBR 渲染真實 FANUC M-10iA 7 節連桿、平行伺服電爪、6 軸 F/T 感測環、頂置 RGB-D 相機龍門架、安全光柵柱與光束、光電料盤 LED、3D 座標軸與虛擬安全圍籬。
2. **雙控制後端熱切換（Dual-Backend Hot-Switching）**
   - **Standalone Rust 120Hz 模式**：零外部依賴，單開 Windows 即可驗證自研 FK、幾何 Jacobian、Yoshikawa 操作度 $w(q)$、多初值自適應 DLS-IK、五次多項式 S-Curve（PTP / LIN）與 120Hz `SafetySupervisor`。
   - **WSL2 ROS 2 Humble（MoveIt 2 + `ros2_control`）模式**：獨立執行緒非阻塞 TCP JSONL 橋接（含最新關節覆寫信箱，切換視窗不積壓不同步），支援 `/compute_ik` 最近分支無翻腕選解、`J6` 解纏繞、單段無停頓 `BLENDED_ARC` 越障弧線、`Pilz PTP/LIN`、OMPL fallback 與即時 `PlanningScene` 同步。
3. **頂置 RGB-D 相機視窗 + 4 步驟手眼定位（SE(2) 隨機旋轉抓取）**
   - 右側面板頂部內嵌 **640×480 @ 15Hz 頂置 RGB-D 相機畫面**（支援 **`RGB+偵測` / `Depth 深度圖` / `Mask 分割`** 切換與收合），即時繪製手臂遮擋剪影（工件被遮擋時切換為 `OCCL` 保持狀態）。
   - 即時顯示 4 步驟座標轉換公式：`① (u, v, d, θ)` → `② 針孔反投影 K^-1 (fx=fy=520)` → `③ 手眼外參 T_base<-cam` → `④ 深度障礙分割／輸送帶編碼器線追蹤`。
   - 內建 **`★ 隨機偏移旋轉工件`**，可將工件於視野內隨機位移與旋轉 `±35°`，手臂自動旋轉 `J6` 對齊夾取並於出料盤擺正放置。
4. **靜態料盤 ↔ 移動輸送帶（Dynamic Line Tracking）一鍵切換**
   - ![Conveyor Dynamic Tracking Showcase](docs/images/arm-cell-conveyor-mode.png)
   - 可隨時切換 **`靜態料盤`** 或 **`移動輸送帶（20 ~ 120 mm/s）`**，場景同步呈現動畫皮帶、鋁合金導軌、下游馬達與 `10,000 PPR/m` 增量編碼器、光電閘門 LED 與青色追蹤視窗。
   - **Standalone Rust**：兩階段預測攔截 + 120Hz 同步水平隨動下降與夾爪閉合。
   - **ROS 2 MoveIt 2**：等待攔截對位點 → 預先計算 7 點連續追蹤 IK 鏈 → 視覺觸發即時透過 `ros2_control` `/fanuc_controller/follow_joint_trajectory` 零延遲水平隨動夾取；**滿 3 件自動換盤**時同步推送即時視覺遙測並強制越障不變量檢查，確保連續多批搬運 0 撞牆。
5. **完整 Sim-to-Real 5 大外部感測器 HIL 與故障注入**
   - 同步發佈標準 ROS 2 話題：`/camera/detected_workpieces`（`PoseArray`）、`/ft_sensor/wrench`（`WrenchStamped`）、`/safety_plc/status`、`/conveyor/status`。
   - 示教器「`感測器 HIL`」分頁支援即時故障注入：相機離線拒絕盲抓、人員闖入光柵觸發 Safety PLC STO（同步急停手臂與切斷輸送帶馬達）、F/T 碰撞過載 `>25N` 急停、夾爪行程／電流異常偵測工件滑脫。

---

## 專案結構（Windows Rust + WSL2 ROS 2 完整收錄）

```text
ros2-arm/
├── crates/
│   ├── arm-kinematics/               # ★ 自研核心：FANUC M-10iA FK/Jacobian/DLS-IK/S-Curve/SafetySupervisor/HIL Sensors
│   ├── arm-plugin/                   # ★ 自研外掛：STL 載入、Pick&Place FSM、輸送帶追蹤、TCP Bridge、egui 虛擬示教器與相機面板
│   │   └── tests/scenario_hil.rs     # 確定性無頭整合測試（含 4 件連續輸送帶自動換盤零撞牆回歸測試）
│   └── arm-demo/                     # 掛載 ArmCellPlugin 的 Axiom Engine 執行檔入口
├── ros2_ws/                          # ★ WSL2 / Ubuntu ROS 2 Humble 工作區（一併收錄）
│   ├── install_deps_wsl2.sh          # 一鍵安裝 MoveIt 2 / Pilz / ros2_control / FANUC 套件並編譯 arm_cell_bridge
│   ├── start_arm_cell.sh             # 一鍵清理殘留節點並啟動 MoveIt 2 + ros2_control + Bridge:9100
│   └── src/arm_cell_bridge/          # ★ 自研 ROS 2 套件（bridge_node.py + arm_cell_bringup.launch.py）
├── content/arm-cell/                 # Axiom World IR v2 工作站場景與 BSD 授權 FANUC M-10iA STL 網格
├── scenarios/                        # 無頭確定性驗證劇本（pick_and_place.scenario.json）
├── scripts/
│   ├── verify_all.ps1                # 一鍵執行 clippy、Rust 測試、無頭劇本與 GPU 截圖驗收
│   └── verify_ros2_e2e.py            # WSL2 ROS 2 + MoveIt 2 + ros2_control 端對端自動驗收腳本
├── docs/
│   ├── images/                       # README 展示截圖
│   ├── architecture-build-vs-buy.md  # 9 層工業架構分析、數學推導與 Sim-to-Real 感測器清單
│   └── interview-demo-guide.md       # 現場 3 分鐘／8 分鐘演示腳本與常見技術問答
├── Launch Demo.cmd                   # Windows 一鍵編譯並啟動 Axiom 3D 數位孿生
├── Start ROS2 Stack.cmd              # Windows 一鍵透過 WSL2 啟動 ROS 2 Humble MoveIt 2 Stack
├── Cargo.toml / Cargo.lock
└── LICENSE
```

---

## 環境需求與安裝步驟

### 1. 下載專案與相依引擎（Windows）
`Cargo.toml` 以同層相對路徑 `../rust_learn` 引用自研引擎 [Axiom Game Engine](https://github.com/gino07172002/axiom-game-engine)，建議放置於同一父資料夾下：

```powershell
# 在同一個工作資料夾下 clone 兩個 repo（引擎資料夾命名為 rust_learn）
git clone https://github.com/gino07172002/axiom-game-engine.git rust_learn
git clone https://github.com/gino07172002/ros2-arm.git arm_control
cd arm_control
```

> 需求：Windows 10/11 + Rust Toolchain（見 [`rust-toolchain.toml`](rust-toolchain.toml)）與支援 Vulkan/DX12 之 GPU。

### 2. 安裝 WSL2 ROS 2 Humble 相依套件（僅在使用 ROS 2 模式時需要）
在已安裝 **WSL2 Ubuntu 22.04 + ROS 2 Humble** 的環境中，進入本專案目錄執行一次安裝與編譯腳本：

```bash
cd /mnt/d/arm_control/ros2_ws   # 依你的實際 clone 路徑調整
bash ./install_deps_wsl2.sh
```

此腳本會安裝 `ros-humble-moveit`、`ros-humble-pilz-industrial-motion-planner`、`ros-humble-ros2-control`、`ros-humble-ros2-controllers`、`ros-humble-moveit-resources-fanuc-*` 並使用 `colcon build` 編譯 `arm_cell_bridge`。

---

## 快速啟動

### 方式 A：單機即時展示（Windows 零 ROS 依賴，120Hz Rust 自研後端）
直接雙擊 **`Launch Demo.cmd`**，或在 PowerShell 執行：

```powershell
cargo run -p arm-demo -- --db data\arm-cell.sqlite --pack content\arm-cell play --start
```

### 方式 B：完整雙系統工業架構（Windows Axiom + WSL2 ROS 2 MoveIt 2 + `ros2_control`）
1. 在已開啟的 Axiom 示教器左上角點擊 **`▶ 啟動 WSL2 ROS 2`**（或手動雙擊 **`Start ROS2 Stack.cmd`**；傳入 `use_rviz:=true` 可開啟 RViz2 並排對照）。
2. 待終端顯示 `MoveIt 2 /move_action ready; published workcell PlanningScene`，示教器亮起綠燈 **`● MoveIt 2 + ros2_control 就緒`**。
3. 切換控制後端為 **`ROS 2 + MoveIt 2 (WSL2)`**，即可自由操作靜態料盤、移動輸送帶動態追蹤、Free Move 與 HIL 故障注入。

---

## 操作快捷鍵與互動說明

| 操作 | 功能 |
|---|---|
| **滑鼠左鍵拖曳 / `Q` `E` `W` `S`** | 360° 無遮擋自由旋轉視角（右側 **`↺ 重設視角`** 一鍵復位） |
| **滑鼠滾輪** | 鏡頭縮放 |
| **右鍵點擊工作台** | 3D 自由移動（Free Move）；點在工件上自動對齊工件中心與旋轉角 `θ`；若點到障礙牆或超界顯示**紅色安全攔截標記** |
| **`Shift` + 右鍵點擊工作台** | 直接移動至貼近抓取高度 |
| **`G` 鍵 / `⬇ 下降夾取・放置`** | Free Move 下即時開合夾爪，或執行 LIN 直線下降夾取／放置並垂直退離 |
| **`Space` 空白鍵** | 立即觸發硬體級 **Cat-1 緊急停止 (E-Stop / STO)**，同時急停手臂與輸送帶 |

---

## 自動化驗證

```powershell
# 1. 一鍵執行完整驗證（clippy + Rust 單元/HIL 測試 + 無頭劇本 + GPU 截圖）
powershell -ExecutionPolicy Bypass -File .\scripts\verify_all.ps1

# 2. 分步執行 Rust 測試（含 9 項運動學/安全單元測試 + 3 項無頭 HIL 場景，含 4 件連續輸送帶換盤零撞牆測試）
cargo clippy --workspace --all-targets -- -D warnings
cargo test -p arm-kinematics -p arm-plugin

# 3. 啟動 WSL2 ROS 2 Stack 後，驗證 MoveIt 2 + ros2_control 端對端搶佔與搬運流程
python scripts\verify_ros2_e2e.py
```

---

## 授權聲明（License）

- 本專案自研程式碼（`crates/`、`ros2_ws/src/arm_cell_bridge/`、`scripts/`、`docs/`）採用 **MIT License**（見 [`LICENSE`](LICENSE)）。
- `content/arm-cell/meshes/` 下的 FANUC M-10iA Binary STL 網格源自 `ros-industrial/fanuc`（`moveit_resources_fanuc_description`），依原授權採用 **BSD-3-Clause License**（見 [`content/arm-cell/meshes/LICENSE-FANUC-BSD.txt`](content/arm-cell/meshes/LICENSE-FANUC-BSD.txt)）。
