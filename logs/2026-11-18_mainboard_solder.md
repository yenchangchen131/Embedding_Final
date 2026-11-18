# 2026-11-18 焊主控板（洞洞板 1）

位置照 `mechanical/mainboard_layout.png`。驅動板用的洞洞板還在鑽孔的人那裡，先焊主控板。

- 擺位：照片 `photos/2026-11-18_mainboard_mockup*.jpg`。原本 USB 朝前會被左前馬達擋住，主控板改轉 90°，USB 朝底板左側外緣。尼龍柱會擋到四個角和 X 排，GND 匯流改走 W 排。
- 排母：40 孔排母剪成 22 孔，量到原本放在編號 16、07，往右移一孔改成 15、06；USB 端第一支腳在 A 排。兩排 22 支腳全部焊。
- 分壓電路：100k（18,T～P）、20k（17,T～W）、104（16,T～V），T 排連到 GPIO 1。

| 量測（DevKitM-1 沒插） | 結果 |
|---|---|
| GPIO 1 到 (18,P)（100k） | 100 kΩ |
| GPIO 1 到 (17,W)（20k） | 20 kΩ |
| (18,P) 到 (17,W) | 120 kΩ |
| GPIO 1 對 GPIO 0、GPIO 2，3V3 對 (16,V) | 不通 |

- 線材：板上的短線用實驗室的 30 AWG 繞線用鍍銀線（F-100），5V 和 KF301 的 GND 用兩條並聯。
- GND 匯流：W 排 03～17 用剪下來的電阻腳，(06,V)～(06,W) 接 DevKitM-1 的 G。量過：G 到匯流兩端通、GPIO 1 到匯流約 20 kΩ、匯流對 3V3 和 GPIO 0 不通。
- XIAO B 的排母改到編號 03 的 K～O 排（原本規劃 M～Q）。
- KF301（S 排，03 = 5V、01 = GND）、XIAO A（03,C～G）、XIAO B（03,K～O）的排母和電源線：5V、GND 用 30 AWG 點對點，5V 和 KF301 的 GND 兩條並聯。量過：5V 四點互通、GND 四點都通到匯流；5V 對 GND、5V 對 3V3、兩個 XIAO 的 5V 對 GND 都不通。
- 第一次通電（DevKitM-1 插在排母上、筆電 USB 供電，Extech MultiMaster 560 直流電壓，黑棒接 W 排匯流）：5V（15,B）4.85 V、3V3（15,V）3.29 V、XIAO A 5V（03,C）4.85 V、XIAO B 5V（03,K）4.85 V、GPIO 1（15,T）0 V（VM 還沒接）。
- 改用行動電源（USB-A 孔，剪開的線只接紅 5V、黑 GND，白、綠分開包好；接之前量過線頭約 5 V）：5V（15,B）4.84 V、3V3（15,V）3.29 V。主控板的電源部分完成。
- 燒 `firmware/base_test`（arduino-cli，FQBN `esp32:esp32:esp32s3`，`/dev/cu.usbserial-1110`）試開機：開機訊息、`p` 印設定、`o` 印里程計都正常。VM 還沒接，GPIO 1 讀不到 6 V 以上，電池電壓照設計用預設 12.40 V。里程計 heading 0.1°：編碼器還沒接、腳位內部上拉關掉，PCNT 輸入浮接數到雜訊，接上編碼器後再看。

## 驅動板 1（照 `mechanical/driver_layout.png`）

- 半板剩 M～X 共 12 排、每排 18 孔（c1～c18 從原本角孔那端數）。TB6612 插在兩條 8 孔排母上，排母在 W、O 排的 c1～c8。照片 `photos/2026-11-18_driver1_*.jpg`。
- 3V3 裸線：直的那段實際焊在 U 排（圖上是 V 排，電路一樣），接 W 排的 c1、c4、c7（PWMA、STBY、PWMB），c2 一段橫線接 O,c2（VCC）；下端延伸到 c9 附近，留給主控來的 3V3 和馬達的藍線。
- 兩顆 330 µF 的腳從板邊的孔彎到 O,c1（VM）、O,c3（GND）。拍照時一顆還立著，要放倒、點熱熔膠。
- 量過都通過：排母相鄰腳不通；PWMA、STBY、PWMB、VCC 互通，3V3 對 AIN、BIN、GND 不通；VM 對 GND 不通（只有電容充電的瞬間嗶一下）；插回 TB6612 後 VM、VCC、GND 兩兩不通。
