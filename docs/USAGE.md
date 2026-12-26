# 操作手冊（自 README 移出）

回到 [README](../README.md)。

## 里程計來源與漂移比較

`sim`／`mapping`／`guide` 預設 `odom_source:=ekf`，由 robot_localization 40 Hz 融合有噪聲的輪速與 IMU 偏航角速度，發布 `/odom` 及唯一的 `odom → base_footprint`。六軸 IMU 不提供絕對航向；位置、航向仍會漂移。Nav2 velocity_smoother 與 SLAM 仍使用 `/odom`／`odom`。此次新增 apt 相依套件，需先重建 compute 映像與 colcon 建置。

比較時每次停止整個模擬，再以相同初始姿態、速度命令及路線各跑一次：

```fish
./scripts/dev.sh mapping odom_source:=ekf
# Stop the previous simulation before starting the comparison
./scripts/dev.sh mapping odom_source:=ground_truth
```

`ground_truth` 保留舊版模擬真值 `/odom` 與 TF；EKF 模式不發布 `odom → sim_world`，避免宣稱估測車體與世界真值永遠一致。兩種模式都發布 `/sim/ground_truth_odom`（`sim_world → base_footprint_gt`），且不橋接真值 TF 或輪速 TF。導航用 RViz 固定座標為 `map`。

在另一個容器終端機觀察自動啟動的漂移監測器：

```bash
ros2 topic echo /sim/odom_drift
ros2 topic hz /odom
ros2 topic echo /wheel_odom_noisy --once
ros2 topic echo /imu/with_covariance --once
```

`/sim/odom_drift` 每 5 秒發布一次 Float32MultiArray，依序為平移誤差（m）、絕對航向誤差（rad）、累積真值路程（m）、平移誤差／路程（m/m）、航向誤差／路程（rad/m）。未移動時最後兩項為 NaN。監測器依時間插值真值，跨越 0.1 秒以上的資料缺口便略過，不外插；資料過期時不重播舊統計。請從出生點開始整段量測，至少比較直線、轉彎與返回起點；真值模式誤差應接近零（含插值殘差），EKF 應呈現非零漂移，預期比單靠輪速積分的偏航穩定，但尚無容器量測數字或保證門檻。種子 42 只固定輪速噪聲序列，不保證物理模擬完全重現。參數、covariance 與離線 `odom_metrics.py` 介面見[架構文件](design/ARCHITECTURE.md)。

## 模式管理與速度仲裁

`guide` 預設 `use_mux:=true`，以 `initial_mode:=guide` 請求啟動模式，保留既有 `./scripts/dev.sh goto` 操作。等待 `/mode_manager/state` 顯示 `GUIDE` 後再送區域目標；切換期間顯示 `IDLE` 並持續輸出零速，會取消舊導航及清除舊命令。若要每次啟動都先待機，傳入 `initial_mode:=idle`。

```bash
./scripts/dev.sh mode idle
./scripts/dev.sh mode guide
./scripts/dev.sh mode teleop
./scripts/dev.sh estop
./scripts/dev.sh reset
```

`estop` 鎖定零速，`reset` 僅回到 `IDLE`，需再明確請求移動模式。也可發布 `std_msgs/Bool` 的 `true` 至 `/safety/stop`；`false` 不會解除急停。模式請求使用 `/mode_manager/request`（`std_msgs/String`，`idle|guide|teleop|estop|reset`）；`/mode_manager/state` 與 `/cmd_vel_mux/active` 為保留最新值的 String。

鍵盤在仲裁流程中必須改送專用輸入，先請求 `teleop`，再於已載入 ROS 環境的終端機執行：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel/teleop
```

Nav2 平滑器輸出 `/cmd_vel/nav`。只有獨立程序 `cmd_vel_watchdog` 發布底盤 `/cmd_vel`。仲裁器以 20 Hz 發布內部 `/cmd_vel_mux/output`；nav 與 teleop 的接收逾時均為 0.5 秒，資料過期後下一次更新歸零。預設由 obstacle_guard 檢查完整雷射、速度相關掃掠足跡及過期資料，再將安全速度交給看門狗；選用 collision_monitor 也接在看門狗之前。看門狗以單調時鐘檢查安全鏈路輸出，超過 0.25 秒未收到命令，於下一個 50 毫秒更新發布零速，模擬暫停不會停止其計時。限速為 0.6 m/s、1.2 rad/s，一般加速度為 0.6 m/s²、1.2 rad/s²，零速安全命令立即生效，預設不倒車。

純邏輯與單獨執行 `cmd_vel_mux` 都預設 `IDLE`，程序重啟不自行恢復先前模式。launch 的 `initial_mode` 是明確的便利性例外：重新執行整個 guide launch（或以相同參數重啟節點）會重新請求該模式；有重啟風險的驗收請使用 `initial_mode:=idle`。launch 未設定自動 respawn。若獨立看門狗已鎖定急停，重啟仲裁器不會解除，仍須 `reset`。

`guide`／`mode_mux` 已停用 `use_mux:=false` 旁路。障礙防護預設 `obstacle_guard:=true`，Nav2 collision_monitor 預設 `collision_monitor:=false`；幾何、故障注入與無視窗驗收命令見 [障礙安全鏈路](design/OBSTACLE_SAFETY.md)。mapping 沒有 Nav2，維持直接鍵盤操作；如需為建圖加上看門狗，可另啟動 `ros2 launch shopping_robot_bringup mode_mux.launch.py initial_mode:=teleop` 並將鍵盤改送 `/cmd_vel/teleop`。禁止同時保留直接 `/cmd_vel` 發布端。看門狗本身、橋接或 Gazebo 同時故障時，軟體無法保證停止；目前未新增 Fortress 的底盤逾時外掛，也沒有硬體安全功能。完整參數與容器驗收步驟見[架構文件](design/ARCHITECTURE.md)。

## 受限網路的 ROS 套件鏡像

只有無法連線 `packages.ros.org` 的網路才需要設定。`ROS_APT_MIRROR` 填入可用鏡像的完整 ROS 2 Ubuntu 套件庫網址（結尾通常為 `/ros2/ubuntu`），fish 範例：

```fish
set -gx ROS_APT_MIRROR https://your-mirror.example/ros2/ubuntu
./scripts/dev.sh build
```

請將範例網址換成實際鏡像。兩個 Dockerfile 都在 `apt-get update` 前處理 deb822 `ros2.sources` 與舊版 `ros2-latest.list`；空值沿用官方來源，保留原本的套件簽章設定。此設定不代理 Docker Hub 或 Ubuntu 套件庫。

## 操作與連接埠

`./scripts/dev.sh help` 列出所有指令。`mapping`／`guide` 分別保留 `slam`／`nav` 別名。`colcon-build`、`colcon-test` 與 `test` 使用暫時運算容器，因此可以先建置、測試，再執行 `up`。`sim` 僅啟動模擬；`mapping/guide` 各自包含模擬，請勿同時執行。模擬指令維持前景執行，Ctrl-C 停止該次工作。`down` 停止容器但保留建置磁碟區。程式修改後重新執行 `colcon-build`；使用 `colcon-test` 後會顯示測試摘要。

| 用途 | 主機位置 | 說明 |
| --- | --- | --- |
| noVNC | `127.0.0.1:6080` | 瀏覽器桌面；被占用時設定 `NOVNC_HOST_PORT` |
| VNC | `127.0.0.1:5910` | 對應容器 5900；可用 `VNC_HOST_PORT` 修改 |
| ROS DDS | 共用網路命名空間 | 顯示容器使用 `network_mode: service:compute`，UDPv4；`ROS_DOMAIN_ID` 預設 28 |

VNC 密碼讀取環境變數，未設定時為 `shopping`；主機連接埠僅綁定迴送介面。兩個容器共享安裝產物，使用 Fast DDS UDPv4，停用共享記憶體傳輸。顯示容器共用運算容器的網路命名空間（連接埠因此發布在運算容器上），避免 Docker 橋接網路上的多播探索失敗；運算容器的 Xvfb 使用顯示編號 50 起跳，避免與顯示容器的 `:99` 衝突。RViz 與 Gazebo 感測器採軟體繪圖；`sim/mapping/guide` 會為運算容器開啟 Xvfb。`gz-gui` 可從顯示容器啟動 Gazebo GUI，用於觀察既有模擬；容器間的 Gazebo 探索仍需實機環境驗證。`AUTOSTART_RVIZ=1` 需先完成建置再啟動顯示容器。

Linux 的操作與 Mac 相同（bash 或 fish 皆可）；若需 sudo，可執行 `env DOCKER='sudo docker' ./scripts/dev.sh up`。自訂世界須保留 `supermarket` 世界名稱及感測器橋接主題；目前 world 參數提供替換檔案路徑，尚未自動推導世界名稱。

## 模擬故障注入與停車驗證

先在獨立模擬啟動 `./scripts/dev.sh guide fault_injection:=true`，等導航就緒後送出有足夠距離的目標。從另一個終端機執行 `./scripts/dev.sh fault-check`，依序檢查前方障礙減速、近障礙停止、雷射掉訊和凍結。每一項須觀測到原本正在移動、故障期間的速度變化，以及清除後正常移動。短路徑提前抵達時可換較長目標重跑。

`fault_injection` 預設關閉。啟用時中繼 `/scan` 和 `/odom`，獨立的 `/sim/ground_truth_odom` 用於驗證。可用 `fault_schedule` 依模擬時間排程，或以 `std_msgs/msg/String` 向 `/sim/fault` 發布 `lidar_drop`、`lidar_freeze`、`lidar_front:0.2`、`odom_freeze` 或 `clear`。停止門檻與限制見 [障礙安全鏈路](design/OBSTACLE_SAFETY.md)。

## rosbag 記錄與離線報告（僅模擬）

先在既有 compute 容器執行 `./scripts/dev.sh colcon-build`，重新啟動 launch。在另一個終端機錄製；固定清單位於 `shopping_zone_manager/config/record_topics.yaml`，預設不錄 `/scan`、TF 或 action 服務。輸出 `bags/NAME/` 由 `/repo` 掛載回主機，已加入 Git 忽略清單，不會覆寫既有 bag。

```bash
# 終端機 A：全新模擬，預設起點與 map／世界原點一致
./scripts/dev.sh guide
# 終端機 B：等待導航就緒後，先開始記錄
./scripts/dev.sh record guide1 --duration 120
# 終端機 C：確認 B 顯示正在錄製，再依序執行；每次等待結果
./scripts/dev.sh goto drinks --timeout 30
./scripts/dev.sh goto snacks --timeout 30
./scripts/dev.sh goto entrance --timeout 30
# B 正常結束並產生 metadata.yaml 後
./scripts/dev.sh eval-bag guide1
```

定位與導航報表的比較須使用相同的地圖、情境和起點姿態。

### 偏航率校正與格網幾何檢查

`yaw-check` 用於**全新、單獨執行的純 sim**。純 sim 沒有 mux／watchdog，命令由 `/cmd_vel` 經 `ros_gz` 直接送至 Fortress DiffDrive；不要同時執行 guide、mapping、鍵盤或其他速度發布器。兩個終端機分別執行：

```bash
./scripts/dev.sh sim headless:=true odom_source:=ekf person:=false
./scripts/dev.sh yaw-check --settle 2 --sample 3 --old-factor 2.0
```

工具以 20 Hz 持續送命令，依序測試 `(linear.x, angular.z)`：`(0, 0.2/0.4/0.6/0.8)` 與 `(0.2/0.4, 0.3)`；每列前零速 1 秒、排除 2 秒暫態，再採樣 3 秒（可調）。由 `/sim/ground_truth_odom` 與 EKF `/odom` 的來源時間戳、位置及解纏偏航估計角速度與平面路徑速率，列出實測／命令比值；原地線速比值不適用。速率來自 pose 差分，不依賴兩種 odometry 的 twist 框架慣例。平面速率含側滑，EKF 位置雜訊也會使路徑長稍增。來源時間須覆蓋採樣窗至少 80%，間隔不得大於 0.3 秒。

完成、Ctrl-C 或錯誤時重複發布零 Twist；資料過期 0.5 秒、時鐘倒退／停止、每列超過 `--wall-timeout 45` 秒或雷射距離低於 `--clearance 0.6` 公尺均中止。弧線可能接近貨架而提前停止，這是失敗的量測，不能作為完整六列驗收；需在模擬中重新選擇空曠起點與朝向後再量測。`--in-place-only` 可先單獨完成四列原地測試；若弧線中止，仍保留四列原地擬合結果。此工具沒有底盤程序失效保護，不能用於硬體；停止工具後也應確認車體停止。

擬合只採四列原地真值比值的算術平均。固定輪速時，里程計輪距校正為 `factor_old × ratio`；但 Fortress **命令轉輪速**使用 `wheel_speed = (v ± w × separation / 2) / radius`，本專案 xacro 的試調方向是 `factor_old / ratio`。工具分別列出 `fixed_wheel_rate_separation` 與 `fortress_command_factor`，不可混用。此公式已核對 [Fortress DiffDrive 原始碼](https://github.com/gazebosim/gz-sim/blob/ign-gazebo6/src/systems/diff_drive/DiffDrive.cc)。例如單點 0.855/0.6 推得候選約 1.404，並非 2.85；摩擦起轉門檻與有線速時的側向滑移不保證符合單一倍率，目前仍保留 2.0。若日後校正，必須重驗低速起轉、Nav2 與跟隨調校。

離線幾何工具不需 ROS，僅需既有 Python 與 PyYAML：

```bash
python3 scripts/checks/map_geometry_check.py
python3 scripts/checks/map_geometry_check.py --map ros2_ws/src/shopping_robot_navigation/maps/supermarket.yaml --json /tmp/map_geometry.json
# Or, inside the existing compute container:
./scripts/dev.sh shell compute
python3 /repo/scripts/checks/map_geometry_check.py --json /tmp/map_geometry.json
```

工具讀取 P2／P5（含 16 位元）PGM、YAML 的解析度／原點／旋轉／占用門檻，直接使用淨空測試所依據的 world SDF 碰撞盒。每個面在預測邊緣附近 `--search 0.3` 公尺內，以切向格子各取最近占用格中心、排除角落並擬合直線；搜尋距離另限制小於物件半厚度，避免把內牆面誤當外牆面。輸出四面偏移中位數、覆蓋率、物件中心平移、旋轉與尺寸倍率，JSON 另有每面旋轉及擬合 RMS。平移／尺寸要求兩面覆蓋至少 50%，缺面標為 `missing`，不補零。這是有對應搜尋範圍限制的估計，單面、厚邊／重影、遮蔽與未知格都限制推論；格中心約有半格量化誤差，不等同量到實際物體表面。

另依 `zones.yaml` 與貨架幾何，輸出區域附近一公尺長走道邊緣的橫向平移／旋轉／寬度倍率。snacks 本次為 +0.005 m／0°／1.000，兩側覆蓋皆 100%；平行貨架無法單獨約束沿走道的定位誤差。詳細全店量測與 AMCL 調整理由見 [進度紀錄](PROGRESS.md)。AMCL 此次為待模擬確認的試調，須先用同一提交格網重新啟動 `guide slam_mode:=map_server` 並跑 `loc-check`；尚無證據需要重建地圖。若仍失敗，保留 JSON 並比較誤差方向、AMCL 更新與 EKF 殘差，再考慮重新 map-tour，勿手改格網或移動區域目標來通過門檻。
## MCU 通訊（預設模擬，選用啟動）

新增 `shopping_mcu_bridge`：標準 ROS 訊息介面、具逾時與急停鎖定的模擬韌體、雙向 heartbeat monitor，以及不用實體裝置的 PTY serial 備援。`./scripts/dev.sh comm-sim` 可在沒有 Gazebo 時獨立啟動；另一終端執行 `./scripts/dev.sh comm-check` 會注入測試運動／故障並列出 PASS／FAIL。先以 `dev.sh up`、`dev.sh colcon-build` 準備容器；兩種傳輸的完整指令見 [micro-ROS 入門](hardware/MICROROS_GUIDE.md)。

`dev.sh comm-up` 明確選用 `comm` profile 啟動 UDP4 agent，`comm-down` 只停止 agent；一般 `dev.sh up` 不受影響。模擬韌體直接使用 DDS，**不經過 agent**，尚未驗證真正 micro-ROS client。guide 可明確傳入 `mcu_comm:=true`，預設 false；資料保持 `/mcu/*`，不更動 Gazebo／EKF。請勿同時啟動 standalone comm-sim 與既有移動流程，也不要對 Gazebo 執行通訊注入驗收。介面、QoS、停止與恢復規則見 [MCU 介面](hardware/MCU_INTERFACE.md)。所有預設都不開實體串列埠。
## 未來硬體介面（預設全部模擬）

[硬體介面規格](hardware/HARDWARE_INTERFACES.md) 定義感測器、底盤、急停與心跳契約。`hardware.launch.py` 是含 Gazebo 的待機介面驗證入口，`use_real_lidar`、`use_real_imu`、`use_real_base` 全部預設 `false`；只有明確選用並提供對應 driver package／launch 才會引入未來驅動，缺設定只記錄錯誤，不探測裝置。入口使用 EKF、待機模式與唯一 `/cmd_vel` watchdog，沒有移動命令來源。目前沒有實體驅動、裝置連線或完整實車 bringup，guide 也尚未整合硬體選項。

## Nav2 fork、TEB 與 apt 對照

`third_party/eurobot_nav2` 是私人儲存庫 `2006wu/Eurobot-2027-Navigation2` 的 git submodule（Humble／Nav2 1.1.16，目前固定於 fork 的 `shopping-car` 分支 `bf60ee0`）。有權限的使用者在**主機**用自己的 Git 憑證初始化；沒有權限的人直接略過，選 `nav2_stack:=auto` 時若找不到 `custom_controller` 與 `custom_nav_to_pose` 會自動使用 apt Nav2。

```bash
git submodule update --init third_party/eurobot_nav2
./scripts/dev.sh build compute
./scripts/dev.sh nav2-build
./scripts/dev.sh nav2-status
./scripts/dev.sh colcon-build
./scripts/dev.sh colcon-test
./scripts/dev.sh test
./scripts/dev.sh up
```

私人原始碼以唯讀掛載進 compute 的 `/nav2_ws/src`，產物留在具名 volume；Dockerfile 不 clone、不接收 GitHub token，`.dockerignore` 排除整個 `third_party`。這能讓公開主專案保留整合設定與固定版本指標，而不複製私人實作。顯示容器維持 apt RViz plugins。`nav2-build` 預設 `--parallel-workers 2` 與 `MAKEFLAGS=-j3`；記憶體較少時可用 `env NAV2_PARALLEL_WORKERS=1 MAKEFLAGS=-j1 ./scripts/dev.sh nav2-build`，不指定架構。

**目前固定版本：** fork `shopping-car` 分支 `bf60ee0` 已含非全向／gentle TEB 參數合約與 opt-in 的 Shrink `safe_recovery`（遵守 `shrink_to`、0.40 m 下限、local／global 各自的 inflation service、optional rival／object layer 逾時、結束或取消時還原）。建置前檢查仍會拒絕缺少合約的版本。2026-10-24 模擬中 fork 建置、連結、lifecycle、BT 與 Shrink 均正常，但 gentle TEB 在店內走道仍常判定阻擋、未能抵達區域目標，因此 launch 預設維持 `apt`（見 PROGRESS）。

`guide` 與直接的 `shopping_robot_navigation navigation.launch.py` 都接受 `nav2_stack:=auto|fork|apt`，預設 `auto`（2026-10-27 起：已建置 fork underlay 就用 fork TEB＋Smac2D，否則自動回退 apt；要比對 apt 請明確指定 `nav2_stack:=apt`），啟動日誌會顯示結果；明確選 `fork` 而找不到兩個套件時會失敗並提示建置。`apt` 保留既有 `nav2_params.yaml` 與 RPP；即使 fork 已建置，也會在移除 fork 搜尋路徑的子程序重新啟動導航，使用 apt binaries。先停掉上一個 bringup，再執行另一種模式：

```bash
./scripts/dev.sh guide nav2_stack:=fork slam_mode:=map_server map:=/ws/src/shopping_robot_navigation/maps/supermarket.yaml
# After stopping the previous bringup with Ctrl-C:
./scripts/dev.sh guide nav2_stack:=apt slam_mode:=map_server map:=/ws/src/shopping_robot_navigation/maps/supermarket.yaml
```

fork 使用 `Slow`（0.30 m/s）／`Fast`（0.40 m/s）TEB、`holonomic: false`、`avoidance_mode: gentle` 與 `use_rival_topic: false`，預設 selector 選 `Slow`／`Loose`，不需額外發布者。`Loose` 維持區域目標 0.15 m／0.25 rad 容差；`NonStopGoalChecker` 沿用 fork 中以 `SimpleGoalChecker` 定義、忽略朝向的 profile 名稱，不是獨立 plugin class。Smac2D 的既有 0.8 m 可接受終點容差維持不變，仍須量測原始目標誤差。指定點導航、區域引導、nav-check 與 map-tour 都使用 `NavigateToPose`，空白 `behavior_tree` 會選新的預設樹。

to_pose 與 through_poses recovery 皆為 `GoalUpdated` 或 `Sequence(Shrink, Wait)`，沒有 Escape。Shrink 使用 fork 的 `safe_recovery: true`：BT `shrink_to=0.45 m`，下限 0.40 m（大於 0.60 × 0.50 m 車體半對角線約 0.391 m），兩個 costmap 各用自己的 inflation service，結束或取消時還原；缺少的 rival／object layer service 只等待 0.05 s 即略過。詳見 [架構文件](design/ARCHITECTURE.md)。

### 記錄兩種導航的同一路線

每輪從全新 guide 模擬、相同出生點、同一張已儲存格網與 `slam_mode:=map_server` 開始，保持 GUIDE 模式；比較期間不送其他 goto、map-tour、nav-check或鍵盤命令。以下步驟分別在兩個終端機執行；每輪檢查結束後先停止 guide，再重新開始，不能在執行途中切換 stack。

```bash
# Terminal 1: first run
./scripts/dev.sh guide nav2_stack:=apt slam_mode:=map_server map:=/ws/src/shopping_robot_navigation/maps/supermarket.yaml
# Terminal 2: record drinks, snacks, produce, household, checkout, entrance
./scripts/dev.sh nav-compare --stack apt --output /repo/output/nav-apt.json
# Stop Terminal 1, restart from spawn with fork, then record again:
./scripts/dev.sh guide nav2_stack:=fork slam_mode:=map_server map:=/ws/src/shopping_robot_navigation/maps/supermarket.yaml
./scripts/dev.sh nav-compare --stack fork --output /repo/output/nav-fork.json
./scripts/dev.sh nav-compare --reports /repo/output/nav-apt.json /repo/output/nav-fork.json
```

工具重用 nav-check 的 `ZoneNavigator(enable_interfaces=False)` 與區域清單，先確認執行中的 controller profile 符合 `--stack`，逐一記錄 action 結果、模擬時間、真值軌跡折線長度及終點平面距離誤差，輸出並列表。真值只接受 `/sim/ground_truth_odom` 的 `sim_world`，不退回 EKF odom；缺值、倒退或超過 0.5 模擬秒的取樣缺口會報錯。時間涵蓋送目標前最近一筆至結果後第一筆真值；失敗／逾時也保留結果，逾時會等待取消確認，無法確認則停止後續目標。`SUCCEEDED` 表示 action 成功，未額外保證終點誤差門檻；需一起檢視 error 欄。不同電腦負載、定位漂移與規劃隨機性仍會影響結果，建議重複多輪。JSON 預設例子存入忽略版控的 `output/`。

完整回歸請在各自獨立的模擬場次執行 `dev.sh nav-check --tolerance-check`、`dev.sh loc-check`、mapping 加 map-tour，以及 `dev.sh guide nav2_stack:=fork fault_injection:=true` 加 `dev.sh fault-check`。Nav2 underlay 的 ABI 檢查與限制見架構文件；本機 Python／靜態 PASS 不代表容器或 Gazebo 通過。
`dev.sh comm-up` 明確選用 `comm` profile 啟動 UDP4 agent，`comm-down` 停止 client 與 agent；一般 `dev.sh up` 不受影響。Python 模擬韌體直接使用 DDS，**不經過 agent**。另以 `./scripts/dev.sh comm-e2e-up` 建置／啟動真正 C／rclc Linux XRCE client、agent 與前景 standalone mux／watchdog／monitor；第二終端執行 `./scripts/dev.sh comm-e2e-check`，驗證心跳、輪速、命令逾時與 PC 心跳失聯。C client 只模擬輪子，沒有裝置連線；本次尚未執行 Docker／ROS 驗收。測試前須停止 Gazebo 及其他韌體，結束後 Ctrl-C 前景 launch 再執行 `comm-down`。guide 可明確傳入 `mcu_comm:=true`，預設 false；資料保持 `/mcu/*`，不更動 Gazebo／EKF。請勿同時啟動 standalone comm-sim 與既有移動流程，也不要對 Gazebo 執行通訊注入驗收。介面、QoS、停止與恢復規則見 [MCU 介面](hardware/MCU_INTERFACE.md)。所有預設都不開實體串列埠。


## 模擬情境

`sim`、`mapping`、`guide`都接受 `scenario:=default`。使用 `./scripts/dev.sh scenario-list` 可在本機列出並驗證五種設定，不啟動 Docker；可用 `PYTHON=/path/to/python` 指定已有 PyYAML 的 Python。情境涵蓋中間走道穿越、1.6 公尺窄走道迎面行人、結帳排隊與不同出生位置／朝向。

```bash
./scripts/dev.sh guide scenario:=aisle_crossing headless:=true \
  slam_mode:=map_server map:=/ws/src/shopping_robot_navigation/maps/supermarket.yaml
# In another terminal, record before sending goals.
./scripts/dev.sh record aisle_crossing_01 --duration 120 /scan /sim/pedestrians
./scripts/dev.sh goto household --timeout 90
./scripts/dev.sh eval-bag aisle_crossing_01
```

錄製命令會阻塞，`goto` 請在第三個終端機執行。每次僅啟動一個移動流程，前一情境 Ctrl-C 完全結束後才啟動下一個。導航情境建議先用標準座標的已存地圖；線上建圖仍可選用。`alt_start` 的 EKF 初始狀態、Gazebo 出生姿態、AMCL `/initialpose` 與 slam_toolbox 定位起點同步選取；`loc-check` 如需再次發布起點，必須加 `-p scenario:=alt_start`。所有驗收仍待維護者在 Fortress 容器實測，操作表與通過條件見 [模擬情境驗收程序](design/SCENARIOS.md) 及 [評估指標](design/METRICS.md#模擬情境與動態行人)。

情境可與 `nav2_stack:=apt|fork|auto` 同時選用，預設為 `auto`；`mcu_comm` 維持預設 `false`。已有 fork underlay 而明確選 apt 時，隔離的導航子程序會保留情境出生姿態，供 slam_toolbox 定位使用。

SLAM 建圖、專用 RViz 視圖、四檔儲存與重載定位的完整操作見 [SLAM 操作說明](design/SLAM.md)；Mac arm64 的本次實測記錄見 [驗收報告](hardware/VALIDATION_ARM64.md)。
