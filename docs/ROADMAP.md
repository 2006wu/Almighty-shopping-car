# 開發時程

目標展示為 12 × 10 公尺的小型模擬商店，恰好四排貨架與三條貨架間走道（各寬 1.6 公尺），包含入口與結帳區。

截至 2026 年 12 月 1 日；2027 年 2 月前以模擬完成演算法與介面。負責範圍維持 SLAM、Nav2 與人物跟隨，其他組員的介面另行協調。

## 階段 0：骨架（2026 年 10 月）

- [x] 建立七個 ROS 套件、安裝設定、launch 與參數檔。
- [x] 建立雙容器、僅限本機的 noVNC 桌面、UDP DDS 設定與操作腳本。
- [x] 建立四輪車、小型模擬商店幾何、共用人物路徑及橋接設定。
- [x] 建立 SLAM、Nav2 與區域動作介面。
- [x] 建立 UWB 純邏輯、模擬節點、安全跟隨狀態與單元測試。
- [x] 加入四排／三走道與目標／人物完整路徑的碰撞淨空測試。
- [x] 支援 ROS apt 鏡像及受限網路建置參數。
- [x] 建立繁體中文架構、協作規範及進度紀錄。
- [x] 在 Linux amd64 Docker 完成映像建置與 ROS／Gazebo 冒煙測試（2026-10-23）。

## 階段 1：模擬啟動與商店建圖（2026 年 10–11 月）

- [x] 確認 amd64 建置、雙容器 DDS（共用網路命名空間）、RViz 與雷射軟體繪圖。
- [x] 確認 Mac arm64（Docker Desktop）建置與執行。（2026-10-27 已完成原生建置、基本建圖與帶路；圖形退出異常仍待修復，見 PROGRESS。）
- [x] 確認 TF、時間、輪子方向與雷射座標；模擬 `/odom` 改用 OdometryPublisher 真值，並以等效輪距係數補償滑移轉向。
- [x] 加入里程計噪聲模型與 IMU／輪速 EKF，取代真值里程計（2026-10-23，預設 `odom_source:=ekf`）。
- [x] 遙控走遍三條走道與入口／結帳區，調整 slam_toolbox，儲存格網與位姿圖（2026-10-23，改以 `dev.sh map-tour` 自動巡航；格網入庫、位姿圖本機重建）。
- [x] 測試離線重新載入地圖與定位，核對區域座標（2026-10-23，slam_toolbox 定位六區 PASS；AMCL 邊界未過，見階段 2 第 4 項）。

## 階段 2：Nav2 與區域引導（2026 年 11 月）

- [x] 改用 Regulated Pure Pursuit，調整足跡、膨脹距離與速度平滑。
- [x] 驗證六個區域與中文別名（即時建圖下連續 10 個目標成功）。
- [x] 驗證動作拒絕／失敗／取消（2026-10-23，`dev.sh nav-check --tolerance-check` 6/6 通過）。
- [x] 驗證 AMCL 替代定位。（2026-12-01：apt 預設六區 PASS，定位 RMSE 0.042 m；fork alt_start 動作回歸 6/6。）
- [x] 加入 AMCL 抵達一致性與 map→odom 跳變防護。（2026-12-01：回呼注入 6/6。實際 Nav2 錯位場次回報 SUCCEEDED，真值距目標 4.50 m，區域導航器以雷射一致率 0.117 拒絕。）
- [ ] 完成動態行人與窄走道穩健性驗證。（2026-12-01：完成 12 秒、30 秒及 57.385 秒的相遇時序。3.00 m 退讓版本真值驗收 5/6，入口一次 yaw 為 0.2004 rad。不讓行壓力場次有零淨空及 ABORTED，窄走道仍待驗證且優先度低。checkout_queue 已排除。）
- [x] Nav2 改用使用者私有 fork（`2006wu/Eurobot-2027-Navigation2`，Humble、Nav2 1.1.16）原始碼建置，取代 apt Nav2，以便修改 Nav2 內部；說明引入方式及私有來源對公開 repo 建置的影響（2026-10-23 決定；2026-10-24 接上 fork `shopping-car` bf60ee0，建置／連結／lifecycle 驗證通過，launch 預設仍為 apt，需 `nav2_stack:=fork`）。（2026-10-27：PR #22 合併，`nav2_stack:=auto` 預設使用 fork，未建置私有子模組時回退 apt）
- [x] 沿用 fork 的 to_pose 行為樹（`navigate_to_pose_w_selector.xml`），只調整恢復：保留 NonStop、保留 Shrink＋Wait、移除 Escape（2026-10-24：to_pose 與 through_poses 樹皆僅 Shrink＋Wait，Shrink safe 模式於模擬中執行並還原）。
- [x] 控制器改用 fork 的 TEB（比 MPPI 好調），完成四輪差速車參數，並與 apt Nav2 的 guided shopping 結果比較。（2026-10-24：fork nav-check 5/6，終點誤差 0.604 m、loc-check 走道卡住，待 t23 footprint clearance 後再比較）（2026-10-27：fork TEB＋Smac2D nav-check 6/6、區域容差 0.043 m，loc-check 六區全過；apt 基準 nav-check 5/5）
- [ ] 改寫 TEB 避障：Eurobot 針對單一對手（rival pose topic）的激進閃避，改為較溫和、較慢的繞行，處理窄走道與行人。

## 平行項目：MCU 通訊與容器拆分（2026 年 10–12 月，2026-10-23 新增）

- [x] 定義與 MCU 型號無關的 micro-ROS 介面：`/cmd_vel`、輪速／encoder、IMU、急停、heartbeat 的 topic、型別、頻率與 QoS，並寫成介面文件。
- [x] 建立模擬韌體節點（命令逾時、斷線與 heartbeat 遺失時輸出零速），透過 Docker 內的 micro-ROS agent 連線。（2026-10-24：模擬韌體與 comm-check 10/10 完成；agent 可啟動，但尚無經 agent 的 XRCE client）（2026-10-26：C／XRCE 模擬客戶端經 agent comm-e2e 7/7）
- [x] 保留純 serial 備援選項（參考 `tdk_peace_and_joy`、`tdk_communication`、`tdk_machine_v1` 的 PC 端 bridge）。
- [x] 撰寫給新手的中文 micro-ROS 設定教學，從 rosserial 經驗銜接（過去用過 STM32 H7、F446RE；「451d」型號待確認）。
- [x] 依功能拆分多容器（暫定：main program、localization、navigation、display，另加 simulation、communication、可選 logging／evaluation；以 compose profiles 降低 Mac arm64 負載），並保留現有雙容器啟動方式；最終方案待使用者確認。（2026-10-26：PR #20 合併，split nav-check 5/5、comm-e2e 7/7；保留雙容器啟動）

## 階段 3：UWB 模擬跟隨（2026 年 11–12 月）

- [x] 比較兩錨點與三錨點，記錄前後歧義與幾何配置的誤差（離線研究，見 UWB_STUDY.md）。
- [x] 掃描測距噪聲、偏差、NLOS 機率、掉包率與更新頻率（離線研究）。
- [ ] 確認人物幾何與 UWB 真值路徑同步、模型位姿橋接正確。
- [ ] 評估濾波延遲、轉彎跟隨、近距停止與重新取得目標。（2026-10-27 PR #24：濾波延遲 0.07 s、follow_turns 誤差 RMSE 0.590／0.593 m、near_stop 5/5、stop_go PASS；重新取得目標情境 NOT_COVERED。2026-12-01：4 秒 UWB dropout 後於 0.053 秒重新取得，預設情境直線／轉彎誤差仍超標。）

## 階段 4：模式、安全與恢復（2026 年 12 月）

- [x] 實作引導／跟隨／待機管理器及唯一的速度命令仲裁（2026-10-23，`use_mux:=true` 預設）。
- [x] 加入獨立命令逾時看門狗、停用流程與重啟安全（2026-10-23）。
- [ ] 整合障礙停止、可選 collision_monitor 與恢復行為。（2026-10-24：obstacle_guard 已合併，obstacle 故障 4/4、follow 故障 7/7 PASS；collision_monitor 與繞行恢復尚未模擬）
- [x] 設計跟隨繞障策略，驗證各狀態切換及故障注入（2026-10-23；fault-check 6/6。NAV2_HANDOFF 中注入、`route_around:=false` 尚未專門驗證；2026-10-27 PR #24：LOS 感知交接、map TF 暫失寬限與有界 BLOCKED_WAIT，fault-check 7/7）。

## 階段 5：穩健性與量測（2026 年 12 月–2027 年 1 月）

- [x] 定義導航成功率、耗時、最小間距、跟隨誤差與停止延遲（2026-10-23，見 METRICS.md；尚未接上模擬記錄）。
- [x] 建立多種人物路徑、初始姿態及動態障礙情境。（2026-10-24：七種情境 YAML 與動態行人；alt_start 6/6、follow_stop_go 追蹤 PASS；aisle_crossing 4/5、follow_turns FAIL 待調）
- [x] 使用 rosbag 記錄與回放，建立可重現的評估報告。（2026-10-24：manifest、eval-verify、eval-summary；模擬 bag 驗證通過，容器內 Git 來源記為 unknown）
- [ ] 2027 年 1 月在 Mac、fish 與 Docker Desktop 逐條演練 README。

## 階段 6：硬體準備（2027 年 1 月）

- [x] 在 arm64 原生環境驗證容器，避免綁定特定板卡 SDK。（2026-10-27 Mac arm64 驗證；不代表車載硬體驗收。）
- [x] 定義真實雷射、IMU、UWB、輪式里程計與底盤命令介面。（2026-10-24：介面與 rosidl 訊息已定義；僅模擬驗證）
- [x] 為未來驅動加入預設 false 的硬體選項與啟用文件。（2026-10-24：use_real_* 預設 false；模擬回歸 nav 5/5、故障 11/11）
- [ ] 設計含時間戳、錨點識別與有效性的 UWB 訊息；校正高度及時間同步。
- [ ] 確認實體急停、速度限制、裝置權限與安全測試場地。

## 階段 7：硬體驗證（2027 年 2 月）

- [ ] 人工監看下，先架空車輪驗證方向、停止及命令逾時。
- [ ] 校正雷射／IMU／UWB 安裝、TF、輪徑、輪距與里程計。
- [ ] 低速建圖、區域導航及跟隨，逐項通過安全測試。
- [ ] 比較模擬與實機指標，記錄差異並完成里程碑驗收。
