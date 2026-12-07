# Stereo-Vision Trash-Catching Bin on ESP32-S3

A trash bin on Mecanum wheels that drives to catch thrown trash. Two XIAO ESP32S3 Sense cameras on the front of the base track the thrown object, an ESP32-S3-DevKitM-1 fits its trajectory to predict where it will land, and a 1 kHz PI speed loop drives the wheels there. Final project for the Embedded Systems Design course at National Central University, completed in December 2026.

Measured on the hardware:

- Camera tracking at 29.6 fps (240×176, YUV422) on each camera
- About 28 ms from frame capture to the main controller (50 LED trials)
- Wheel speed loop: 0 to 200 rpm in 55 ms (to 90%, wheel off the ground)
- A 30 cm move, forward or sideways, reaches 90% in 516 to 532 ms and comes within 1 cm in 551 to 570 ms (wheel odometry, lab floor)

![Software data flow](figures/final_05_dataflow.svg)

Software data flow (labels in Chinese): each camera sends blob centroids with a frame pulse, the main controller turns them into timestamped rays, fits the trajectory by weighted least squares and passes the landing point to the control loop.

The rest of this README and the project notes are in Chinese.

## 自動接垃圾桶

嵌入式系統設計期末專題。丟的人站在桶子前方約 2 m 丟垃圾，底板前面的兩台 XIAO ESP32S3 Sense 拍下垃圾飛行的路徑，ESP32-S3-DevKitM-1 算出落點，四個麥克納姆輪把桶子移過去接。

- 做到哪、接下來怎麼做、怎麼留紀錄：[implementation.md](implementation.md)
- 設計：[feasibility_and_design.md](feasibility_and_design.md)，討論過程：[discussion_summary.md](discussion_summary.md)

| 資料夾 | 內容 |
|---|---|
| `firmware/` | Arduino 程式，`results/` 是量測的原始輸出 |
| `mechanical/` | 接線表、底板和電路板的圖、孔位圖 |
| `logs/` | 上機紀錄 |
| `notes/` | 實驗（`experiments/E*.md`）和決策紀錄 |
| `photos/` | 照片，檔名開頭是日期 |
| `sim/` | 接住率模擬 |
| `calibration/` | 鏡頭校正的照片和結果 |
| `tools/` | 產生圖和網頁的程式 |
| `figures/`、`blueprint.html` | 設計文件用的圖 |
| `archive/` | 舊版文件 |

## 組員用

- 網頁（實作紀錄、設計兩個分頁）：<https://claude.ai/artifact/XDMNZgwExwyKwbfx6SR2nS>
- 用 AI 做事：先讀 [CLAUDE.md](CLAUDE.md)
