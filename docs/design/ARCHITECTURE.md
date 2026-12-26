# 系統架構

預設運算容器處理 Gazebo Fortress、感測器橋接、TF、SLAM、Nav2與區域導航；顯示容器執行 Xvfb、openbox、VNC／noVNC 與按需啟動的 RViz。顯示與運算共用網路命名空間、Fast DDS UDPv4-only 設定與領域編號，不依賴跨容器共享記憶體。下圖是預設單運算容器的邏輯關係。

選用 `split` profile 時，相同節點定義透過角色開關拆為 `sim`（Gazebo、模型與模擬感測／MCU）、`localization`（EKF 與 SLAM／AMCL）、`navigation`（Nav2／BT）、`app`（區域導航與 mux／watchdog）；`compute` 保持閒置，作為所有服務共用的網路命名空間與操作工具入口。`display` 沿用既有服務；`comm` profile 保留 micro-ROS agent／XRCE 模擬客戶端，`record` profile 提供 rosbag／評估工具。角色容器重用同一運算映像與安裝卷，主題名稱不變；`use_sim_time=true`、TF 唯一來源與 watchdog 唯一發布 `/cmd_vel` 的限制不變。跨容器主題、啟動順序、Mac／Linux 操作及 XRCE 壁鐘限制見 [容器操作說明](CONTAINERS.md)。

```mermaid
flowchart LR
  subgraph compute[運算容器]
    gz <-->|Gazebo Transport| bridge[ros_gz_bridge]
    bridge -->|/scan /imu /wheel_odom /joint_states /clock| sensors[ROS 感測與真值]
    sensors --> noise[輪速噪聲與 IMU covariance]
    noise --> ekf[robot_localization EKF]
    ekf -->|/odom 與 odom 到 base_footprint| tf
    rsp[robot_state_publisher] -->|/tf /tf_static| tf[TF]
    sensors -->|/scan /odom| slam[slam_toolbox 或 AMCL]
    slam -->|/map 與 map 到 odom| nav[Nav2]
    point[RViz 或座標客戶端] -->|NavigateToPose action| nav
    zone[zone_navigator] -->|NavigateToPose action| nav
    request[/shopping/goto_zone/] --> zone
    zone -->|/shopping/zone_status /shopping/zone_markers| ui[狀態與標記]
    nav -->|/cmd_vel_nav| smooth[velocity_smoother]
    smooth -->|/cmd_vel/nav，僅 GUIDE| mux[cmd_vel_mux]
    mux -->|/cmd_vel_mux/output| guard[obstacle_guard]
    guard -->|/cmd_vel_guard/output| watchdog[獨立 cmd_vel_watchdog]
    guard -. 選用 .-> collision[Nav2 collision_monitor]
    collision -->|/cmd_vel_collision/output| watchdog
    watchdog -->|/cmd_vel| bridge
  end
  subgraph display[顯示容器]
    rviz[RViz2]
    desktop[Xvfb 與 openbox] --> vnc[x11vnc 與 noVNC]
    rviz --> desktop
  end
  tf --> rviz
  sensors --> rviz
  ui --> rviz
  vnc -->|6080 或 5910，僅迴送介面| browser[Mac 瀏覽器]
```

```mermaid
flowchart TD
  map[map] -->|slam_toolbox 或 AMCL，互斥| odom[odom]
  odom -->|EKF；真值模式改由 OdometryPublisher，互斥| footprint[base_footprint]
  footprint -->|固定| base[base_link]
  base --> fl[front_left_wheel]
  base --> rl[rear_left_wheel]
  base --> fr[front_right_wheel]
  base --> rr[rear_right_wheel]
  base --> laser[laser_link]
  base --> imu[imu_link]
  odom -->|僅 ground_truth 模式，固定轉換| world[sim_world]
```

`sim`、`mapping`、`guide` 都接受 `odom_source:=ekf|ground_truth`，預設 `ekf`，不支援執行途中切換。兩種模式都保留原始 `/wheel_odom` 與 `/sim/ground_truth_odom`；後者框架為 `sim_world → base_footprint_gt`。其 Gazebo TF 主題 `/sim/ground_truth_tf` 不橋接；DiffDrive 的 `wheel_tf` 也不橋接，避免同一車體有多個 TF 來源。

| 模式 | `/odom` 與 `odom → base_footprint` 唯一來源 | 世界座標關係 |
| --- | --- | --- |
| `ekf`（預設） | `robot_localization/ekf_node`，40 Hz、`two_d_mode: true`、`world_frame: odom` | 不發布 `odom → sim_world`；真值不接入估測 TF 樹 |
| `ground_truth` | 額外啟用舊 OdometryPublisher 與 `bridge_ground_truth.yaml` | 保留舊 `odom → sim_world` 單位轉換 |

用兩個橋接檔隔離真值模式專用的 `/odom`、`/tf`，並以相同 `odom_source` 條件控制 xacro 舊真值外掛與 launch 節點，避免 EKF 與模擬器同時發布車體 TF。真值模式有獨立的診斷真值外掛與舊輸出外掛，兩者使用相同模擬位姿。

EKF 設定安裝於 `shopping_robot_gazebo/config/ekf.yaml`，僅融合 `/wheel_odom_noisy` 的 vx、vyaw 與 `/imu/with_covariance` 的 vyaw；輪式位置是相同編碼器資料的積分，不重複融合。六軸 IMU 沒有磁力計或外部航向基準，因此排除模擬器提供的絕對 orientation，也不融合加速度；yaw 仍會隨陀螺儀偏差漂移。此選擇依 [robot_localization 感測器設定說明](https://github.com/cra-ros-pkg/robot_localization/blob/humble-devel/doc/configuring_robot_localization.rst)，參數順序依 [Humble EKF 範例](https://github.com/cra-ros-pkg/robot_localization/blob/humble-devel/params/ekf.yaml)。

IMU 三軸角速度使用標準差 0.005 rad/s、偏差平均幅度 0.0005 rad/s、偏差標準差 0.0001 rad/s；三軸加速度分別為 0.05 m/s²、0.01 m/s²、0.002 m/s²。偏差由 Gazebo 抽樣，正負號可能不同，並非指定固定正偏差；格式依 [SDFormat 感測器規格](https://sdformat.org/spec/1.6/sensor/)。`wheel_odom_noise` 使用 ROS-free `odom_noise.py`，預設種子 42、線速度比例 1.01、角速度比例 1.02、Gaussian 標準差 0.01 m/s 與 0.02 rad/s；這些都是同名節點參數。種子只控制此 Python 輪速噪聲序列，不控制 Gazebo IMU 或物理引擎。輪速融合 covariance 下限為 0.02² 與 0.10²，對滑移角速度保留較大不確定度，讓陀螺儀主導偏航速度。節點同時保留 `/imu` 的時間戳、框架與量測，輸出角速度 covariance 0.005²、加速度 covariance 0.05²，orientation covariance 首項為 −1，避免橋接器回傳零 covariance 或模擬絕對朝向被誤用。`/wheel_odom_noisy` 的 pose 保留原始輪式積分值，只有 twist 加噪，不能把該 pose 當成加噪速度的積分結果。

`odom_drift_monitor` 在兩種模式都啟動，將 `/sim/ground_truth_odom` 以相鄰時間戳線性插值到 `/odom` 時間（yaw 取最短角），最多跨 0.1 秒，不外插。資料過期 0.5 秒後不再發布；時間倒退會清空歷史。每 5 秒記錄並發布 `/sim/odom_drift`（Float32MultiArray），順序為平移誤差 m、絕對最短航向誤差 rad、累積真值路程 m、平移誤差 m/m、航向誤差 rad/m。路程為已配對樣本間真值平移距離總和，未移動時兩個每公尺指標為 NaN；純旋轉不能用每公尺指標評估。ROS-free `odom_metrics.py` 可直接處理時間對齊的 `Pose2`。目前比較共用出生原點的座標，不做事後最佳對齊；更改出生姿態、重啟 EKF 或中途啟動監測器時需自行處理原點與統計期間，不能把初始偏移當作漂移性能。


`guide` 預設同時啟動 SLAM 與 Nav2。模擬原點為機器人初始平面位置 `(0, 0)`，朝向正 x。展示場景為 12 × 10 公尺的小型模擬商店，四排貨架中心 x = −3.6、−1.2、1.2、3.6，皆涵蓋 y = 1 至 5，寬 0.8 公尺。三條貨架間走道中心為 x = −2.4、0、2.4，淨寬皆為 1.6 公尺，大於 1.2 公尺需求；車寬 0.50 公尺與 0.55 公尺膨脹半徑可容納於走道。前後橫向通道位於 y = 0 與 5.9。南側 y = −3 留寬 2 公尺入口，結帳櫃臺位於 `(4.5, −1)`，導航目標在櫃臺西側 `(3, −1)`。

預設情境的機器人明確以世界姿態 `(0, 0, 0.02)`、roll／pitch／yaw 皆為 0 出生；0.02 公尺為落地餘量。`odom` 初始平面原點與世界一致，`map` 使用此起點建圖；定位時也須載入相同座標的地圖與初始姿態。六個 `map` 區域目標位於三條走道與入口／結帳前的自由空間。純 Python 測試直接解析 SDF 的實際碰撞盒，檢查四排／三走道數量、寬度、出生點的 0.7 公尺淨空、雷射前方 ±30 度至 0.7 公尺的自由空間與每個目標的 0.55 公尺淨空，以及人物每個航點和整段循環路徑的 0.30 公尺淨空，避免另外維護一份失同步的配置。

## 套件與介面

| 套件 | 責任 |
| --- | --- |
| shopping_robot_description | 車體尺寸屬性、四輪關節、雷射、IMU 與其 TF |
| shopping_robot_gazebo | 世界、行人障礙情境、模擬啟動、單向橋接設定 |
| shopping_mcu_bridge | 模擬 MCU、序列通訊及連線狀態監控 |
| shopping_robot_slam | 非同步建圖、序列化位姿圖定位 |
| shopping_robot_navigation | Humble Nav2、Regulated Pure Pursuit、代價地圖、速度平滑、可選 AMCL |
| shopping_robot_bringup | 建圖與導航入口、模式仲裁啟動與 RViz |
| shopping_zone_manager | 區域資料驗證、別名查詢、NavigateToPose 動作客戶端、離線評估報表、模式狀態機與獨立速度看門狗 |

### 區域導航狀態與取消

`shopping_zone_manager/goal_tracker.py` 為不匯入 ROS 的狀態機；`node.py` 負責執行送出與取消效果。世代計數器將接受、結果、取消回覆綁定至同一個目標，舊世代事件不會覆寫目前狀態。流程為 `IDLE → PENDING → ACTIVE → SUCCEEDED／ABORTED`，拒絕目標為 `REJECTED`；取消經過 `CANCELING`，直到 action result 才回報 `CANCELED`。取消遭拒或通訊例外回報 `CANCEL_FAILED` 並保留忙碌狀態，不能視為已停止。

常駐節點統一處理 `/shopping/goto_zone`，`goto_zone` 不再自行送 action，因此共用預設 `BUSY` 政策。節點參數 `preempt` 預設為 `false`，啟用後只保留最新排隊要求，舊動作結束後才送新目標；取消失敗或接受回覆逾時會清除排隊要求。`UNKNOWN_ZONE` 與 `UNAVAILABLE` 不送 action，忙碌時的新要求不改變舊目標生命週期。`/shopping/zone_status` 使用 `CODE: text`，`ACTIVE` 的距離回饋限速約 1 Hz；`/shopping/cancel`（Empty）與 `/shopping/cancel_goal`（Trigger）共用非阻塞取消流程。

`response_timeout` 預設 5 秒，以單調時間判定；推進狀態的計時器使用穩定時鐘，即使模擬暫停仍能回報 `TIMEOUT`。目標姿態與標記時間戳仍使用一致的 `use_sim_time`。尚未接受時要求取消，收到 handle 後立即取消；逾時亦保留 future 與未結束標記，延遲接受的 handle 立即取消，直到舊請求確定結束才允許新目標。若 DDS 永遠不回覆，無法取得 handle，也無法證明已停止，因此保持忙碌，需維護者檢查 Nav2。遺失結果時同樣保留 handle 供後續取消，不自行假定成功。

`goto_zone --timeout`（預設 300 秒）保留 Nav2 伺服器 15 秒等待上限，並在 Ctrl-C／期限到達時要求取消、有限等待結果；`cancel_zone` 的服務成功只表示已處理要求。共用狀態主題沒有呼叫者識別碼，目前限定單一互動呼叫者。`nav_action_check` 在專用模擬操作時段使用同一 adapter 的獨立實例，不建立第二組指令／服務端點，以 map 座標 `(50, 50)` 作為不可達目標（`unreachable goal`），讀取安裝版所選格網規劃器（Smac2D／NavFn）的容許值，確認與 SDF 牆面所圍商店外框及實際全域成本地圖外框的距離皆超過容許值加 1 公尺；再要求 `ABORTED`／`REJECTED`，保留單項逾時取消。以 `/odom` 確認取消後停止，預設輸出五項檢查表。`--tolerance-check` 增加正常區域抵達誤差檢查，成功結果後取得新鮮 `/odom`，預設誤差上限 0.35 公尺（`--max-final-error` 可調），表格列出誤差；直接比較 odom 與 map，限模擬原點對齊且漂移可忽略時使用，不補償 map→odom 修正。常駐管理器須保持閒置，且不得同時執行鍵盤或其他 action client。其離線語法檢查與狀態機 pytest 不取代 Humble 容器建置及 Gazebo 驗收。

## 模式管理與速度仲裁

純邏輯位於 `shopping_zone_manager/mode_control.py`，不匯入 ROS。`ModeManager` 處理導引、待機、遙控與急停的切換，`VelocityMux` 負責來源優先序、模式許可、逾時、有限值檢查與限速，`VelocityLimiter` 限制一般加速度。`cmd_vel_mux` 程序整合模式管理與仲裁，`cmd_vel_watchdog` 為另一個程序，僅由它發布 `/cmd_vel`，原本橋接與 Fortress DiffDrive 不變。

```mermaid
flowchart LR
    request["/mode_manager/request String"] --> manager[模式狀態機]
    stop["/safety/stop Bool"] --> manager
    stop --> watchdog[獨立輸出看門狗]
    manager -->|取消全部目標| cancel["NavigateToPose CancelGoal 服務"]
    manager -->|模式許可| mux[速度仲裁]
    nav[Nav2 velocity_smoother] -->|/cmd_vel/nav，僅 GUIDE| mux
    keyboard[鍵盤] -->|/cmd_vel/teleop| mux
    mux -->|/cmd_vel_mux/output 20 Hz| guard[障礙防護]
    guard --> watchdog
    watchdog -->|/cmd_vel 20 Hz| bridge[ros_gz → DiffDrive]
    manager --> state["/mode_manager/state"]
    mux --> active["/cmd_vel_mux/active"]
```

| 模式 | 許可來源與行為 |
| --- | --- |
| IDLE | 持續零速；所有新移動都需明確模式請求 |
| GUIDE | nav |
| TELEOP | teleop |
| ESTOP | 鎖定零速，只有 reset 可返回 IDLE；false 急停訊息不解除 |

每次有效模式請求立即發布零速、清除來源快取，經至少一次零速更新後才可能啟用新模式。離開 GUIDE 必須取消全部 NavigateToPose 目標；進入 GUIDE 也先取消舊目標，以保護重啟情境。透過 `/navigate_to_pose/_action/cancel_goal` 的 `action_msgs/srv/CancelGoal` 送出零 UUID、零時間戳。Humble ActionClient 沒有 cancel-all API，未使用新版 API。需等取消服務成功、回覆中被取消的各目標均收到相符終止狀態、動作狀態沒有 ACCEPTED／EXECUTING／CANCELING，且 nav 非零命令已安靜 0.55 秒才啟用新模式。服務未就緒、回覆失敗或無法確認目標終止時保持 IDLE 零速，不以逾時強行放行。快速切換及 reset 不會清除尚未完成的取消責任；舊世代回覆不得解除新請求的停止條件。從待機啟動 TELEOP 不需 Nav2 服務。


| 介面／參數 | 預設與用途 |
| --- | --- |
| `/mode_manager/request` | String：idle、guide、teleop、estop、reset |
| `/mode_manager/state` | String：大寫狀態，可靠且保留最新值；切換等待期間為 IDLE |
| `/cmd_vel_mux/active` | String：nav、teleop、none、idle、estop；無效輸入加上 `:invalid` |
| `/safety/stop` | Bool：true 立即急停並鎖定；false 不解除 |
| `nav_timeout`／`teleop_timeout` | 0.5／0.5 秒，以單調接收時間判定 |
| `safety_stop_timeout` | 0.5 秒；純邏輯保留安全零速來源，ROS 急停另走鎖定狀態 |
| `safety_stop_priority`／`teleop_priority`／`nav_priority` | 100／30／10；先套模式許可再排序 |
| `max_linear`／`max_angular` | 0.6 m/s／1.2 rad/s，非有限輸入整筆視為零並標記；非平面分量也拒絕 |
| `linear_acceleration`／`angular_acceleration` | 0.6 m/s²／1.2 rad/s²；零速及零分量不經減速斜坡，預設不倒車 |
| 看門狗 `timeout` | 0.25 秒，預設每 0.05 秒檢查並持續發布零速 |
| `initial_mode` | 節點及獨立 mode_mux launch 為 idle；guide launch 分別為 guide |
| `use_mux` | 整合導航固定 true |

`use_mux:=true` 時，Nav2 velocity_smoother 的 `cmd_vel_smoothed` 與 behavior_server（spin／backup／drive_on_heading／assisted_teleop 恢復行為原本直接發布 `cmd_vel`）都以節點範圍重新映射導向 `/cmd_vel/nav`，controller_server 內部的 `cmd_vel_nav` 不變；因此 `/cmd_vel` 只有輸出看門狗一個發布者。

仲裁器與看門狗的 timer 使用 STEADY_TIME，接收逾時採 `time.monotonic()`；所有 ROS 節點仍傳入相同 `use_sim_time`，感測器與 TF 保持模擬時間。來源逾時後下一個 50 毫秒更新歸零，輸出看門狗則在最後一筆仲裁命令後 0.25 秒逾時，再加最多一個 50 毫秒更新及傳輸排程延遲。純邏輯的 `VelocityMux.output()` 支援零速只送一次（`zero_period=None`）或低頻重送；ROS 預設持續 20 Hz 送零，作為獨立看門狗的存活訊號。看門狗直接監聽急停與 reset，即使仲裁器卡住也會鎖定急停。

重啟後 `ModeManager` 與單獨啟動的仲裁節點一律從 IDLE 開始，沒有持久化移動狀態。guide 的 `initial_mode` 為操作便利性明確例外，重新啟動相同 launch／保留相同參數會重新請求移動；驗收重啟安全時用 `initial_mode:=idle`，再以 `dev.sh mode MODE` 啟用。launch 不自動 respawn。只可有一個仲裁器與一個看門狗；若看門狗本身或橋接／模擬器也失效，本軟體鏈不能保證停止，未宣稱 Fortress 內建有已設定的命令逾時。`use_mux:=false` 沒有這層保護，須保持舊流程互斥。mapping 不啟動 Nav2，維持原本接線；需要保護時另外啟動 mode_mux 並把鍵盤改送 teleop 專用輸入。


## 模擬設計決策

| 決策 | 原因 |
| --- | --- |
| 預設 EKF 融合輪速與陀螺儀，真值模式明確選用 | 滑移轉向的輪式 yaw 誤差大，以較低 gyro covariance 降低其影響；保留真值供比較，實際漂移數據仍待容器量測 |
| DiffDrive 等效輪距 = 幾何輪距 × `skid_track_factor`（2.0），車輪摩擦 0.5 | 四輪側向摩擦讓小角速度命令幾乎無法轉向；實車需重新校正此係數 |
| Regulated Pure Pursuit，先原地轉向再前進 | DWB 在 1.6 公尺走道切角卡住；RPP 對差速／滑移底盤較穩定 |
| 世界加入四個不對稱地標、slam_toolbox 縮小迴圈搜尋範圍 | 四排相同貨架間距 2.4 公尺，曾讓地圖整體跳一個走道 |
| 顯示容器共用運算容器網路命名空間 | Docker 橋接網路的 DDS 多播探索失敗 |
| `ROS_APT_MIRROR` 建置參數 | 部分網路無法連線 packages.ros.org |

## 安全鏈路

Nav2 以雷射代價地圖規劃，底盤速度經仲裁、障礙防護及獨立看門狗。急停鎖定零速，需明確重設後才能重新選擇導引模式。參見 [障礙安全鏈路](OBSTACLE_SAFETY.md)。

## 版本參考

Fortress 外掛與感測器依據 [Fortress 感測器文件](https://gazebosim.org/docs/fortress/sensors/)；Nav2 參數名稱以 [Humble 官方設定](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/params/nav2_params.yaml) 為準；橋接使用 [ros_gz Humble 設定格式](https://github.com/gazebosim/ros_gz/blob/humble/ros_gz_bridge/test/config/full.yaml)。SLAM 啟動方式另核對 [Humble 官方 launch](https://github.com/SteveMacenski/slam_toolbox/blob/humble/launch/online_async_launch.py)。這些參考不代表本骨架已完成容器整合測試。

## 模擬故障注入

模擬可選用故障中繼器，對雷射訊息掉訊、凍結或加入近障礙，並支援凍結估測里程計。車體真值保留獨立來源。驗收方式見 [操作手冊](../USAGE.md#模擬故障注入與停車驗證)。

## rosbag 離線評估資料流

`dev.sh record` 透過 `scripts/eval/record_bag.py` 載入區域管理套件的 `config/record_topics.yaml`，以 Humble sqlite3 和模擬接收時間保存至主機共用的 `bags/`。不錄雷射與 TF，使用獨立 `sim_world` 真值及既有區域狀態還原指標。`bag_to_eval.py` 是讀取 ROS 訊息的薄層；`bag_converter.py` 以純 Python 進行有界時間同步、區域回合還原與保護狀態事件轉換，再交給既有 `eval_report`。`eval-bag` 產生觀測 JSONL、轉換中繼資料與 JSON／Markdown 報告；固定場景採 map→世界零位移與零旋轉，其他對齊須明確提供。完整來源、缺資料與回放隔離規則見 [評估指標](METRICS.md#rosbag-記錄轉換與可重現流程)。這是旁路資料處理，不新增命令來源或改動 TF 所有權。

## MCU 通訊層（選用，2026-10-24）

`shopping_mcu_bridge/config/interface.yaml` 是標準訊息介面的唯一來源；`sim_mcu_firmware` 直接使用 DDS 模擬 MCU，`serial_bridge` 預設用程序內 PTY 與相同安全模型交換 CRC16 二進位訊框。兩者只訂閱 watchdog 輸出的 `/cmd_vel`，不新增速度發布者，輪速／encoder／IMU／狀態都隔離於 `/mcu/*`，不接入現有 EKF 或 TF。輪模型由 description xacro 取得輪徑與有效輪距；沒有新增馬達、裝置或板卡驅動。

`mcu_link_monitor` 發布 `/pc/heartbeat`，檢查 MCU heartbeat／status／急停；選用 `estop_on_link_loss` 時向既有 `/mode_manager/request` 請求 estop。安全期限使用單調壁鐘，訊息 stamp 使用 ROS 時鐘。失聯恢復需要三筆新 heartbeat，MCU latch 與 PC 模式急停均須明確重設。純邏輯、codec、transport 與 ROS 節點分開測試。

`comm.launch.py` 選 `sim_ros` 或 `serial_loopback`；guide 以預設 false 的 `mcu_comm` 引入並沿用 `use_sim_time`。獨立 `dev.sh comm-sim` 才啟動額外 mux／watchdog。compose `comm` profile 的 agent 預設 UDP4:8888、無裝置映射，僅供未來真正 XRCE client；目前兩種模擬均不經 agent。未來硬體 EKF 接法、serial 的雙重啟用條件與驗收限制見 [MCU_INTERFACE.md](../hardware/MCU_INTERFACE.md) 與 [MICROROS_GUIDE.md](../hardware/MICROROS_GUIDE.md)。

## 未來硬體介面

雷射、IMU、輪式里程計、底盤命令與急停的準備規格見 [HARDWARE_INTERFACES](../hardware/HARDWARE_INTERFACES.md)。`hardware.launch.py` 為預設全部模擬、待機的介面驗證入口；明確選用實體來源會停用對應的模擬 ROS 輸出，未指定未來驅動時只記錄錯誤。

## 私人 Nav2 fork underlay 與選擇流程

主專案是公開儲存庫，Eurobot Nav2 fork 是私人儲存庫，因此以 `third_party/eurobot_nav2` submodule 固定版本，由主機使用者自己的 Git 憑證初始化。不將私人 C++ 複製進主專案，也不在 Dockerfile clone；建置 context 的 `.dockerignore` 排除 `third_party`，image build 無需 GitHub token。只有依需求調整的 BT XML 複本與購物車參數放在主專案。無權限的協作者略過 submodule，保留 apt 開發流程。

compute 唯讀掛載 `../third_party/eurobot_nav2/src → /nav2_ws/src`，`nav2_build`、`nav2_install`、`nav2_log` 三個具名 volume 承接產物。入口依序 source `/opt/ros/humble/setup.bash`、存在的 `/nav2_ws/install/setup.bash`、存在的 `/ws/install/setup.bash`；workspace 建置、測試與長期容器 exec 共用此入口。fork 建置用獨立 Bash 入口只 source apt，避免前次建置的 fork／應用層污染。commit 在主機解析並傳入建置容器，避免 worktree 的 `.git` 相對路徑在容器內失效。`nav2-status` 列出主機 checkout commit 與上次成功通過 linkage 檢查的 build commit；版本不同時須重建。失敗建置可能留下部分產物，不應據 setup 檔存在就當作驗收通過。

唯一建置清單為 `docker/nav2_fork_packages.txt`，`colcon build --packages-up-to` 只走清單與其相依閉包。涵蓋導航 servers、BT、behaviors、controller、NavFn、Smac、smoother、velocity smoother、lifecycle、map server、costmap、waypoint、msgs／util／core／common，另加 `custom_controller`、`custom_nav_to_pose`。fork 規劃器改用由 fork 原始碼建置的 Smac2D（套件版本 1.1.20），與 fork 1.1.16 的 core／costmap 一起放在 `/nav2_ws`。不得把 apt Smac 1.1.20 外掛載入 fork planner_server，以免混用 C++ ABI；apt 模式仍使用隔離環境內的系統 Smac2D。Eurobot docking、custom layers、camera offset、navigation2_run 與 fork RViz plugins 都不在清單。固定 Release、`BUILD_TESTING=OFF`，預設兩個 colcon workers／make 三工，可用環境變數降低。

依選定套件的 CMake／package.xml 檢查後，image 補上 GraphicsMagick++（map server）、Eigen3／yaml-cpp（custom controller）、OpenCV／cv_bridge／image_transport（waypoint follower）、CMake／編譯器／pkg-config，並明列 BehaviorTree.CPP v3、bondcpp、nav2_voxel_grid；其餘 ROS 相依由 Humble navigation2／bringup apt 安裝。這份 TEB 是 fork 自有實作，不使用 Ceres／g2o；Smac 的 CMake／package.xml 需要 OMPL、nlohmann JSON、Eigen3、eigen3_cmake_module、angles 與 OpenMP；映像明列 `ros-humble-ompl`、`nlohmann-json3-dev`、`libeigen3-dev`、`ros-humble-eigen3-cmake-module` 與 `ros-humble-angles`，OpenMP 由原生編譯器提供。未執行 rosdep install 或任何跨架構／板卡 SDK 安裝。

### apt 套件與 ABI 邊界

`nav2_amcl`、`nav2_bringup`、RPP、collision_monitor 與其他未 fork 套件留在 apt。覆蓋 `nav2_util`、`nav2_msgs`、`nav2_costmap_2d`／core 後，apt shared libraries 可能在執行時載入 fork 版本；即使同為 Humble／1.1.x，也可能有 ABI、訊息型別或行為不一致。`--allow-overriding` 只是承認覆蓋，不能證明相容。

`nav2-build` 成功後 source underlay，以 `scripts/nav2/check_nav2_linkage.py` 對 fork shared libraries、apt `libnav2*.so`（含 RPP／collision monitor）及 AMCL 執行 `ldd -r`，缺 library、未定義 symbol 或非零結束碼都使建置失敗，通過才寫 build commit。這能攔截動態連結缺失，無法偵測 C++ layout／vtable 語意變化或 DDS 訊息相容問題；維護者仍須以當前 image apt 版本執行 colcon、AMCL lifecycle 啟動、action／取消／recovery 與 Gazebo 真值回歸。若失敗，回報精確 symbol 與套件版本，決定在 fork 修正 ABI 或增加必要的原始碼重建範圍，不能略過檢查假裝通過。display 不掛 fork，沿用 apt RViz plugins；跨容器 action／訊息仍要驗證。

`nav2_stack:=apt|fork|auto` 預設 `auto`（2026-10-27 起）：容器內已建置 fork 時使用 fork TEB＋Smac2D，否則回退 apt；比對 apt 須明確選用 `apt`。選擇 helper 不匯入 ROS。`auto` 以 ament index 同時出現 `custom_controller` 與 `custom_nav_to_pose` 選 fork；明確 `fork` 缺套件就失敗；`apt` 保留原參數與 RPP。只換 YAML 並不能換回 apt binaries，所以在 fork underlay 存在而選 apt 時，launch 用移除 `/nav2_ws` 搜尋路徑的環境啟動子程序，source apt 與應用層的 `local_setup.bash`（不重播已記錄的 underlay），再執行相同導航 launch。guide 將選擇參數傳入導航，其他 SLAM、EKF、模擬、模式管理流程不變；AMCL 仍是 apt 套件。一次只執行一個 bringup。若曾建置 fork，未初始化的主機 checkout 不會自動刪除既有 underlay volumes；`auto` 仍依容器 index 判定，要比對 apt 請明確選 apt。

### TEB、BT 與速度出口

`nav2_params_fork.yaml` 從原購物車參數複製，只調整 controller、BT 與 recovery plugins；frames、時間、車體 footprint、代價地圖、膨脹與速度平滑參數維持相同；apt 與 fork 皆採 Smac2D；fork 保留膨脹層 `inscribed_radius_floor: 0.25`、安全 Shrink 等專屬設定。`Slow`／`Fast` 使用 `teb_controller::TebController`，0.30／0.40 m/s、0.8 rad/s，平移／角加速度 0.4 m/s²／1.5 rad/s²。非全向與 gentle 參數使用 fork 平行工作的合約：不輸出側向速度，遇人降至最多 0.15 m/s，距離 0.45 m 停止，等待 1.5 s 再請求重規劃，關閉 rival topic。這些是待模擬調整的初始值，不是性能驗收。建置前 `check_nav2_contract.py` 會確認 TEB 原始碼包含八個新參數名稱；初始 pin `31c3ef1` 尚無合約而被拒絕；目前固定在已含合約的 `shopping-car` `12f06c4`。

fork NavFn 的未知格處理先判定 `cost >= 253`，使未知格 255 無法依 `allow_unknown` 通行；household／drinks 的 `goal_cost=253` 因此改由 Smac2D 避開此缺陷。兩個 stack 的 GridBased 參數一致：`tolerance: 0.8`、`downsample_costmap: false`、`max_planning_time: 2.0`、`cost_travel_multiplier: 2.0`、`allow_unknown: true`，移除 NavFn 專用 `use_astar`／`dijkstra_full_expansion`。預設 stack 仍為 apt。

`check_nav2_contract.py --source-only` 用於首次建置前的 TEB 合約檢查；不加此選項時也檢查 fork install。建置後 `check_nav2_linkage.py` 共用此檢查，在執行 `ldd -r` 前要求 `/nav2_ws/install` 內存在可用的 `libnav2_smac_planner_2d.so`（支援一般及合併安裝），缺少或失效符號連結皆明確拒絕 apt 外掛回退。這項檢查不能證明既有安裝產物來自目前 checkout，仍須重建並比對 build commit。

已對 `12f06c4` 原始碼搜尋核對 Smac 使用的 API：`GlobalPlanner::configure/createPlan` 簽章、`Costmap2DROS::getUseRadius/getRobotFootprint`、成本圖索引與 mutex、`Costmap2DPublisher` 建構式、`InflationLayer::computeCost`、`LineIterator`、`declare_parameter_if_not_declared` 與 geometry helpers 皆可在 fork core／costmap／util 找到，未發現缺少的 API。Smac 的套件版本較新，本次僅做原始碼檢視，未編譯或執行；仍須原生建置、連結及模擬回歸，不能據此保證完整 ABI／行為相容。

controller selector 預設 `Slow`，goal checker selector 預設 `Loose`，可無外部 topic publisher 執行；`Precise` 與 fork 原有名稱 `NonStopGoalChecker` 也有定義。後者實際是 `SimpleGoalChecker` profile、yaw 容差 6.28 rad；沒有臆造不存在的 `nav2_controller::NonStopGoalChecker` class。一般區域目標使用 `Loose` 的 0.15 m／0.25 rad 容差，Smac2D 終點容差仍為 0.8 m。

安裝的 `navigate_to_pose_shopping.xml` 保留 fork StopController／ResetRecovery／RecoveryNode／重規劃與 selector 結構，僅將 recovery 改為 `GoalUpdated OR Sequence(Shrink, Wait)`，完全移除 Escape。launch 用 `RewrittenYaml` 將預設 to_pose BT 改成 ament share 的絕對路徑。載入的額外 libraries 是 `nav2_stop_controller_bt_node`、`nav2_reset_recovery_bt_node`、`nav2_shrink_action_bt_node`，selector libraries 沿用 fork 同名實作。所有導航入口用 `NavigateToPose` 且不指定 BT，所以會使用新的預設 XML；沒有另行改動多目標 BT。

behavior server 與 velocity smoother 出口仍 remap `/cmd_vel/nav`；fork StopController 在 `bt_navigator_navigate_to_pose_rclcpp_node` 上直接發布絕對 `/cmd_vel`，因此另加該節點專用 remap。controller 的 `cmd_vel → cmd_vel_nav` 內部平滑鏈維持不變，預設 mux／watchdog 才能發布最終 `/cmd_vel`。`use_mux:=false` 仍保留既有明確選用的舊接線，驗收預設須為 true。

### Shrink 上游限制與後續驗收

XML 的 `shrink_to=0.40 m` 提案高於車體半對角線 `sqrt(0.30²+0.25²) ≈ 0.391 m`，意圖避免 recovery 把規劃淨空縮到車體之內；**目前 fork 實作無法落實此提案**：

- （已於 fork `bf60ee0` 以 opt-in `safe_recovery` 修正）原 `Shrink::onRun` 忽略 `shrink_to`、InflationLayer 寫死 0.15 m 並把 `inscribed_radius_` 設為 0；購物車參數開啟 `safe_recovery`，Eurobot 預設行為不變。
- Shrink 另等待 `/rival_layer/set_mode` 與 `/object_layer/set_mode`，兩者未載入，會逾時跳過並增加 recovery 延遲。local／global inflation layers 都使用同一個絕對 service 名稱，實際哪一層收到請求也須檢查。
- Shrink 的目標來源為 `/move_base_simple/goal`，正常 `NavigateToPose` 不發布該 topic，因此終點 cost 判斷不保證對應目前目標；其 costmap 索引亦缺範圍保護。Wait 只有 Shrink 成功後才會執行。

上述差異位於禁止修改的 fork，保留實作並記錄，下一步由 fork 維護者處理半徑、目標來源與 service／索引問題，再以窄走道、受阻目標、取消／更新目標驗證。不能以本專案的 XML／YAML 靜態測試宣稱 recovery 已安全可用。

比較工具的資料流為同一份 zones 清單 → nav-check 共用的 ZoneNavigator → NavigateToPose → 模擬真值取樣 → 每目標 JSON → ROS-free 並列表。需以相同格網、起點與 AMCL 設定分開重啟 apt／fork，記錄 action 結果、模擬時間、真值路徑長度及原始目標平面誤差；真值不完整時不產生誤導性的成功量測。具體指令見 README。純 Python 測試涵蓋選擇、apt 環境隔離、資料量測與並列表；配置測試覆蓋 BT／TEB 名稱、速度路由、容器掛載與建置範圍，靜態檢查排除由私人儲存庫自行維護的 third_party 檔案。

## 情境與動態行人

`shopping_robot_gazebo/config/scenarios/*.yaml` 經純 Python `scenarios.py` 驗證，選定世界座標的出生姿態與行人。`default` 不加入行人。launch 只解析一次，在暫存目錄產生本次 SDF 與解析後設定。

動態行人是具 visual、collision、慣性且停用重力的 1.7 公尺圓柱，隨情境寫入世界 SDF。`pedestrian_mover` 由 `/simulation/pedestrian_poses` 取得實際位置，使用有速度上限的追蹤命令，透過 ROS Twist → Ignition Twist 橋接驅動 `ignition-gazebo-velocity-control-system`。碰撞模型供物理引擎使用，visual 供 gpu_lidar 渲染；需在容器核對 `/scan` 與成本地圖確實出現行人。延遲前人物停留在首航點，延遲是開始走動的時間，不是出現時間；速度為 0 則全程靜止。

選用此方式是為避免依賴不同 Humble `ros_gz` 修訂版的 set_pose 服務橋接差異，也避免 actor 視覺動畫缺少碰撞幾何。依據 [Humble bridge 介面](https://github.com/gazebosim/ros_gz/blob/humble/ros_gz_bridge/README.md) 的 Twist topic 轉換及 [Fortress VelocityControl 實作](https://github.com/gazebosim/gz-sim/blob/ign-gazebo6/src/systems/velocity_control/VelocityControl.cc)；目前 humble 分支已列出 SetEntityPose，不能推定所有既有安裝版本都有它。額外行人的 Twist 控制不需要該服務型別。主要人物自 2026-10-26 改用持續連線的 SetEntityPose 橋接，取代每次啟動 `ign service` 程序；本次原生映像的 ros_gz 0.244.26 已確認提供介面與橋接。舊映像需重新建置，不回退至較慢的 CLI 控制。

`/sim/pedestrians` 是量測自 Gazebo 的 `geometry_msgs/PoseArray`，frame 為 `sim_world`，與 `/sim/ground_truth_odom` 相同；順序固定為 YAML 的 pedestrians 順序，也不發布估算路徑位置冒充真值。無行人情境不啟動 mover，也沒有此 topic。資料過期時停止行人命令；Fortress 外掛本身沒有命令逾時，節點遭強制終止的故障仍須結束整個模擬。

出生姿態寫入 Gazebo spawn 與 EKF 的 15 維 `initial_state`。獨立 `scenario_initial_pose` 節點等待 `/initialpose` 訂閱者及模擬時鐘後發布一次 AMCL 起點；需等定位就緒才移動。slam_toolbox 定位使用明確 `map_start_pose` 覆寫，不修改 Nav2 launch／參數。預設出生仍為 `(0,0,0)`；替代起點改變機器人在世界中的位置，並未重定義世界原點。標準地圖、zones 與離線檢查假設 map→world 為單位轉換，不得用待評估的 map→odom 校正真值；自訂地圖需另外驗證座標關係。

情境與 Nav2 stack 選擇共存：guide 保留 `scenario`、`nav2_stack`、預設關閉的 `mcu_comm` 與人物唯讀位姿橋接。導航 launch 宣告選用的 `spawn_x`／`spawn_y`／`spawn_yaw`，隔離 apt 子程序時明確轉送；三者皆有值才覆寫 slam_toolbox 定位起點，未提供時保留原 dock 設定。預設模式沿用 Nav2 → mux → watchdog → `/cmd_vel`，本次合併未新增底盤速度發布者。

SLAM 的專用俯視 RViz、地圖完整性檢查、儲存與重載驗收見 [SLAM 操作說明](SLAM.md)。
