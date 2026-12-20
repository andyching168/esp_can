# esp_can：Luxgen 7 MPV/SUV（2009–2014）CAN2 解碼器

給改裝安卓車機的 Luxgen 7 MPV/SUV 用的 ESP32-S3 韌體。它接在 OBD 接頭的 CAN2 腳位上（車機／資訊娛樂匯流排，500 kbit/s），同時做三件事：

1. **按鍵 → USB 鍵盤**：把方向盤／面板按鍵（CAN ID `0x475`）轉成 USB HID 鍵盤按鍵，補上一般安卓機沒對應到的 6 大按鍵和方向鍵。
2. **SLCAN 串流**：透過 USB CDC 輸出所有收到的 CAN 訊框（LAWICEL/SLCAN 格式），可直接用 python-can（`interface="slcan"`）、SavvyCAN、slcand 讀取。
3. **JSON 車況**：送出 `E1` 後輸出一行一行的 JSON，包含檔位、車速、方向燈、燈光、里程、方向盤角度、橫擺角速度（yaw）；冷氣狀態只在變化時或收到 `H` 指令時送出。

可以搭配[模仿原車機介面的 Godot Launcher](https://github.com/andyching168/think_plus_godot_launcher) 使用。

## 硬體

- ESP32-S3（esp32-s3-devkitc-1）＋ CAN 收發器
- 使用 ESP32-S3 **內建 TWAI** 控制器：TX = GPIO5，RX = GPIO4，不需要 MCP2515
- 開機預設為 ACK 模式（跟原本的韌體一樣）。之前用只聽模式測試時收不到訊框，原因還在確認中。`A0` 切換成只聽模式，`A1` 切回 ACK 模式

## 安全設計

- 一般的 SLCAN 發送指令（`t` `T` `r` `R`）**一律拒絕**
- 唯一可能發送的只有 NM 心跳模擬（`N7xx`）：開機時關閉，主機 3 秒沒更新或發生任何發送錯誤就自動關閉

## 編譯與燒錄

```bash
pio run
esptool --chip esp32s3 --port /dev/ttyACM0 --before no-reset --after watchdog-reset write-flash 0x10000 .pio/build/esp32-s3-devkitc-1/firmware.bin
```

燒錄前按住 BOOT 再插上 USB，讓板子進入下載模式。燒完如果 CAN2 沒有資料，請熄火再發動；若還是沒有，檢查接線。

## 相關文件

完整的 CAN DBC、訊號說明、JSON 協定（`PROTOCOL.md`）和 Android Kotlin 範例都在 [Luxgen_L91_DBC](https://github.com/andyching168/Luxgen_L91_DBC)。

## 版本

- 目前版本：ESP32-S3 內建 TWAI，有 SLCAN 和 JSON 輸出
- 舊版（外接 MCP2515、只做按鍵轉鍵盤）：tag [`v1-mcp2515`](https://github.com/andyching168/esp_can/tree/v1-mcp2515)

## 授權

MIT
