# 給 AI 的說明

這個 repo 是嵌入式系統設計期末專題「自動接垃圾桶」：車上的兩台 XIAO ESP32S3 Sense 拍丟過來的罐子，ESP32-S3-DevKitM-1 算出落點，四個麥克納姆輪把桶子移過去接。組員是彥璋（GitHub yenchangchen131）和聲全（GitHub TerryTanJR）。repo 是公開的。

## 先讀什麼

1. `implementation.md`：〈目前狀態〉和〈未來優化〉。接下來要做的事照〈未來優化〉的順序。
2. `feasibility_and_design.md`：設計。腳位在 4.5 節，攝影機座在 3.3 節，電源在 4.1～4.2 節，操作方式在 5.3 節，IDEF0 和 GRAFCET 在第 6 節。
3. 動到接線時：`mechanical/assembly.md`（步驟和實際的接法，驅動板 L、R 的孔位編號對照也在這裡）、`mechanical/perfboard_wiring.md` 和 `mechanical/*.png` 的圖。
4. 之前的實驗和決定：`notes/experiments/E*.md`、`notes/decisions.md`、`discussion_summary.md`、`logs/`。

## 紀錄規則

每做完一步（焊一段、量一次、跑一次程式）就記錄，不要等到最後：

- **上機紀錄** `logs/YYYY-MM-DD_<主題>.md`：誰做的、做了什麼、量到的數字（附單位和量哪兩點）、照片檔名。遇到問題寫現象、原因、解法。同一天同一個主題就接在同一個檔案後面。
- **照片** `photos/YYYY-MM-DD_<內容>.jpg`：英文小寫加底線。HEIC 先轉 JPG。使用者傳照片時，存進來並寫進當天的 log。
- **序列埠輸出** 原樣存到 `firmware/<程式>/results/YYYY-MM-DD_runN.txt`，不要只存摘要。
- **實驗** `notes/experiments/E<編號>.md`：有目的、有量測結果的寫一頁，固定寫目的、設定、結果、結論、限制、原始資料的位置。下一號是 E17（E05 保留給找罐子的上機測試）。
- **決定** 改了設計或接法，在 `notes/decisions.md` 的表加一列：日期、決定、原因、出處。設計也要跟著改 `feasibility_and_design.md`，並在它最後的〈版本紀錄〉加一行。
- **進度** 更新 `implementation.md` 的〈目前狀態〉和〈未來優化〉，日期也要改。
- 數字一定要是實際量到的。使用者沒給的數字不要自己填，問他。

## 公開 repo 要注意的

- 照片和影片進 Git 前先看有沒有拍到人臉，拍到的不要放進來。
- Wi-Fi 帳密只放 `firmware/*/secrets.h`，不進 Git，從 `secrets.example.h` 複製一份自己填。

## 安全和不能做的事

- DevKitM-1 是課堂借的：只插在排母上，不焊、不黏、不上熱熔膠。
- 筆電接主控 USB 前，先拔掉行動電源那條線，不要兩種電源同時接。
- 三用電表量電壓時紅棒插 V·Ω，不要插 10A（等於短路）。接電池量電壓時先拔 DevKitM-1，VM 量 18 AWG 的焊點，不量排母的腳。
- 通電前先不接電量短路（5V、3V3、VM 對 GND）。第一次通電一次只接一種電源。
- TB6612 的 VM 上限 15 V，3S 電池充飽 12.6 V，不要接更高的電源。
- 讓車子移動的指令先講要送什麼，等使用者回「好」再送。

## Git

- 開始前 `git pull --rebase`，做完一步就 commit 並 push，在 `main` 上改。
- commit message 用 Conventional Commits、英文：`<type>(<scope>): <description>`，例如 `docs(logs): record the right bundle soldered`。
- `design_document.pdf` 是產生出來的，不進 Git。

## 網頁

網頁 <https://claude.ai/artifact/XDMNZgwExwyKwbfx6SR2nS> 有兩個分頁：「實作紀錄」（`implementation.md` 加 `notes/experiments/`）和「設計」（`feasibility_and_design.md`，不含〈版本紀錄〉）。上機紀錄和決策紀錄不放網頁，只在 repo。

- 網頁是從 repo 產生的，下次有人從 repo 重建會蓋掉只改在網頁上的內容，所以同樣的修改一定也要寫回 repo 的 `.md`（圖存成檔案放 `mechanical/`），並 push。
- 先改 `.md`，再重建、發布：`uv run --no-project --with markdown --with pypdf python tools/build_design_doc.py <輸出資料夾> [PDF 路徑]`，輸出的 `design_document.html` 就是網頁內容，用 Artifact 工具發布到上面的網址。
- 發布前先讀線上版本，和自己上一次的版本比對；有別人改過、還沒寫回 repo 的內容，先寫回 `.md` 再重建，不要蓋掉。

## 寫法

- 文件用繁體中文，平實直接，不用口號、比喻和填充詞；沒驗證過的事不要寫得太篤定。
- 圖以產生它的程式（`tools/make_*.py`）為正本，改圖就改程式再重新產生。
- 實驗頁之間、和設計文件之間用相對路徑連結，例如 `[E10](E10.md)`、`設計文件 4.5 節`。
