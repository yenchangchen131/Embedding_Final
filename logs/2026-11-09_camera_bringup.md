# 2026-11-09 XIAO ESP32S3 Sense 上機紀錄（第 1 片）

環境：Arduino IDE 1.8、esp32 core 2.0.14、開發板 XIAO_ESP32S3、PSRAM OPI、Upload Speed 921600、
USB CDC On Boot Enabled、Partition Default with spiffs (3MB APP)、序列埠 /dev/cu.usbmodem11401。
照片在 ../photos/2026-11-09_*.jpg。

## 1. 開箱

內容：XIAO ESP32S3 主板、Sense 鏡頭板（鏡頭 OV3660，不是設計文件寫的 OV2640）、2×7 pin 排針 2 條、
散熱片 2 片（1 片附藍色導熱膠）、2.4 GHz FPC 天線（U.FL）、XIAO 貼紙、塑膠盒和泡棉。
主板和鏡頭板分開裝，要自己疊。

## 2. 第一次組裝（錯）

鏡頭板疊在主板一端、錯開一截（photos/2026-11-09_xiao_stack_wrong.jpg），散熱片貼在主板正面的金屬殼上。
B2B 接頭其實沒有接上。

## 3. CameraWebServer 一開機就當機重開

範例預設 `#define CAMERA_MODEL_ESP_EYE`，沒改成 XIAO。序列埠不停重開：

    （panic 開頭被捲掉，看得到的部分）EXCCAUSE: 0x0000001c  EXCVADDR: 0x00000000
    Backtrace: 0x4203a146:0x3fcebe10 0x420332b5:0x3fcebe60 0x42032e06:0x3fcebe90 0x42003949:0x3fcebee0 ...
    rst:0xc (RTC_SW_CPU_RST),boot:0xa (SPI_FAST_FLASH_BOOT)

0x1c = LoadProhibited，讀位址 0（空指標）。改成 `#define CAMERA_MODEL_XIAO_ESP32S3`。

## 4. 上傳失敗

    Changing baud rate to 921600
    A fatal error occurred: No serial data received.

esptool 已連上晶片（ESP32-S3 rev v0.2，MAC e0:72:a1:fc:03:74），切鮑率後收不到資料。
推測是舊程式當機重開讓 USB 斷線。做法：按住 B 再按 R 進下載模式後上傳，或降到 115200。之後重傳成功。

## 5. Camera init failed with error 0x105

    E (521) esp_core_dump_flash: No core dump partition found!
    Camera init failed with error 0x105

0x105 = ESP_ERR_NOT_FOUND，SCCB 位址上沒有鏡頭回應。型號已確認是 XIAO、core 2.0.14 支援 OV3660，
原因是第 2 步的鏡頭板沒有接上。重新疊成整片蓋在主板上、鏡頭落在 USB-C 那一端
（photos/2026-11-09_xiao_stack_correct.jpg）。

## 6. 成功

    WiFi connected
    startCameraServer(): Starting web server on port: '80'
    startCameraServer(): Starting stream server on port: '81'
    Camera Ready! Use 'http://192.168.10.53' to connect

Wi-Fi 用 KsLab-2.4G。瀏覽器 Start Stream 有畫面。

## 7. 發熱

Stream 時板子很燙。Seeed Wiki 的實測（室溫約 27°C、WebCamera 程式）：背面 Thermal PAD 不加散熱片最高 63.6°C，
雙散熱片 53.5°C。散熱片要貼在主板背面的 Thermal PAD（ESP32S3 晶片正下方），不是正面金屬殼
（正面會被鏡頭板蓋住）。已改貼在背面。

## 8. 幀率測試

見 ../firmware/fps_test/results/。
