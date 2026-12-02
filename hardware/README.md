# 硬體（佔位）

尚未定案，先列出要放在這裡的內容：

- BOM（車體、馬達／驅動、電源、運算單元）
- 接線圖與電源分配
- UWB 錨點擺放（兩／三錨點比較見 [docs/research/UWB_STUDY.md](../docs/research/UWB_STUDY.md)）
- 雷射安裝位置與 TF
- MCU 型號（STM32 H7／F446RE 等，待確認；寒假 bring-up 分支假設使用 Nucleo-G431RB）；介面見 [docs/hardware/MCU_INTERFACE.md](../docs/hardware/MCU_INTERFACE.md)

軟體介面與驗證文件在 [docs/hardware/](../docs/hardware)。

明確選用的獨立實機入門：[寒假 micro-ROS 測試](winter_microros/README.md)（ROS 2 Humble，社群／實驗性；已編譯，尚未實機驗收）。

同一分支也可用 `./scripts/dev.sh base-test` 單獨模擬底盤，觀察輪式里程計、IMU 與 EKF。模擬入口與本分支的實機接線及通訊流程分開，操作見 [模擬底盤測試](../docs/USAGE.md#單獨測試模擬底盤)。
