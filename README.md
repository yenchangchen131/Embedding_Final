# 自動接垃圾桶

嵌入式系統設計期末專題。丟的人站在桶子前方約 2 m 丟球，底板前面的兩台 XIAO ESP32S3 Sense 拍下球的路徑，ESP32-S3-DevKitM-1 算出落點，四個麥克納姆輪把桶子移過去接。

- 網頁（實作紀錄、設計兩個分頁）：<https://claude.ai/artifact/XDMNZgwExwyKwbfx6SR2nS>
- 做到哪、接下來怎麼做、怎麼留紀錄：[implementation.md](implementation.md)
- 設計：[feasibility_and_design.md](feasibility_and_design.md)，討論過程：[discussion_summary.md](discussion_summary.md)
- 用 AI 做事：先讀 [CLAUDE.md](CLAUDE.md)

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
