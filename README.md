# Stereo-Vision Trash-Catching Bin on ESP32-S3

A trash bin on Mecanum wheels that drives to catch thrown trash. Two XIAO ESP32S3 Sense cameras on the front of the base track the thrown object, an ESP32-S3-DevKitM-1 fits its trajectory to predict where it will land, and a 1 kHz PI speed loop drives the wheels there. The controllers are GRAFCET charts synthesized into C, following the IDEF0/GRAFCET design method taught in the course. Final project for the Embedded Systems Design course at National Central University, completed in December 2026.

Measured on the hardware:

- Camera tracking at 29.6 fps (240×176, YUV422) on each camera
- About 28 ms from frame capture to the main controller (50 LED trials)
- Wheel speed loop: 0 to 200 rpm in 55 ms (to 90%, wheel off the ground)
- A 30 cm move, forward or sideways, reaches 90% in 516 to 532 ms and comes within 1 cm in 551 to 570 ms (wheel odometry, lab floor)
- Caught 9 of 10 thrown empty soda cans in a lab floor test (7 of 10 in an earlier run the same day, before the bin waited in standby after each return)

![Software data flow](figures/final_05_dataflow.svg)

Software data flow (labels in Chinese): each camera sends blob centroids with a frame pulse, the main controller turns them into timestamped rays, fits the trajectory by weighted least squares and passes the landing point to the control loop.

The rest of this README and the project notes are in Chinese.

## 自動接垃圾桶

嵌入式系統設計期末專題，組員陳彥璋、譚聲全。丟的人站在桶子前方約 2 m 丟紅色可樂空罐，底板前面的兩台 XIAO ESP32S3 Sense 拍下罐子飛行的路徑，ESP32-S3-DevKitM-1 算出落點，四個麥克納姆輪把桶子移過去接。

- 成果、遇到的問題和未來優化：[implementation.md](implementation.md)
- 設計：[feasibility_and_design.md](feasibility_and_design.md)，設計階段的討論：[discussion_summary.md](discussion_summary.md)
- 期末報告和簡報：[report/](report/)

| 資料夾 | 內容 |
|---|---|
| `firmware/` | Arduino 程式。車上跑的是 `car`（主控）和 `trash_detect`（XIAO），其他是單項測試，`results/` 是量測的原始輸出 |
| `diagrams/` | IDEF0、GRAFCET 和系統架構圖（draw.io 原始檔和 PNG） |
| `mechanical/` | 組裝步驟、接線表、底板和電路板的圖、攝影機座 |
| `notes/` | 實驗（`experiments/E*.md`）、決策紀錄、每天做了什麼 |
| `logs/` | 上機紀錄 |
| `photos/` | 照片和影片，檔名開頭是日期 |
| `sim/` | 接住率模擬 |
| `calibration/` | 鏡頭校正用的棋盤格和量測值 |
| `tools/` | 產生圖和網頁、鏡頭校正、無線燒錄的程式 |
| `figures/`、`blueprint.html` | 設計文件用的圖 |
| `report/` | 期末報告（Word、PDF）和簡報 |

## 怎麼用

- **編譯**：Arduino esp32 core 2.0.14。主控選 ESP32S3 Dev Module（`esp32:esp32:esp32s3`），XIAO 選 XIAO_ESP32S3、PSRAM 選 OPI（`esp32:esp32:XIAO_ESP32S3:PSRAM=opi`），序列埠都是 115200。`secrets.h`（實驗室 Wi-Fi，不進 Git）從同資料夾的 `secrets.example.h` 複製。
- **手機**：連車子的 Wi-Fi `TrashCatcher`（密碼 `catch1234`），開 <http://192.168.4.1/>。看狀態、電池、兩台鏡頭、落點和接住次數，開始接罐子、待機、回原位、停止，待機時可以遙控。
- **BOOT 鍵**：短按開始接罐子或待機，長按回原位，停止後長按解除。開機時不要按著，不然會進燒錄模式。
- **RGB 燈**：白 開機、綠 待機（電池低於 10.5 V 黃閃）、藍 接球中、藍閃 判斷、青 回原位、紅 停止。
- **無線燒錄**：主控在待機或停止時 `tools/ota.sh car <IP>`。XIAO 先在手機送 `A W`（或 `B W`）開 Wi-Fi，再 `tools/ota.sh trash_detect <IP>`，燒完再送一次關掉。
- 主控和 XIAO 的指令寫在 `firmware/car/car.ino` 和 `firmware/trash_detect/trash_detect.ino` 開頭，操作流程和停止條件在設計文件 5.3 節。
