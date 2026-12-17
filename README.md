# Vision-based Sokoban Hackathon（NTNU Robot and Computer Vision）

用一台往下拍的相機偵測格子場地、瓶蓋和機器人，讓 Pocketbot 在場地上推瓶蓋（Sokoban）。

```
field/       視覺系統（Python + OpenCV）
pocketbot/   Pocketbot 韌體（以 Midnight Make 廠商韌體為基礎）＋電腦端路徑工具
```

## 座標系

所有程式共用同一套格子座標：**(0,0) 是畫面左上角的交叉點，x 往右、y 往下，1 = 一格**。
方向 N = 畫面上方（y 變小），順時針為 E、S、W。

---

## 1. 視覺系統 `field/`

需要：`pip install opencv-contrib-python numpy`（OpenCV 4.7 以上，要有 `cv2.aruco`）

| 檔案 | 用途 |
|---|---|
| `calib/capture.py`、`calib/calibrate.py` | 鏡頭校正（棋盤格），輸出 `calib/camera.npz` |
| `calib/chessboard.pdf` | 棋盤格，A4 以 100% 原尺寸列印（9×6 內角點、每格 25 mm） |
| `detect_field.py` | 找出格線的所有交叉點 |
| `setup_field.py` | 空場地拍一次：算單應性 H、存空場地俯視圖 → `field.npz` |
| `detect_caps.py` | 跟空場地相減找瓶蓋（任何顏色），回報格子座標 |
| `robots.py` | 追蹤機器人身上的 AprilTag（tag36h11），回報位置與朝向，含視差修正 |
| `vision.py` | 整合以上全部，每秒輸出一包 JSON |

### 使用步驟

```bash
cd field

# (1) 鏡頭校正：換相機或改解析度才需要重做
cd calib
python capture.py --cam 0      # 棋盤換位置、換角度，按空白鍵存 15~25 張，q 離開
python calibrate.py            # RMS < 1 px 即可
cd ..

# (2) 架好相機、場地清空，拍空場地（相機之後不能動，動了就重跑）
python setup_field.py --cam 0  # 按空白鍵

# (3) 即時偵測：s = 存原始畫面，q = 離開
python vision.py --cam 0
```

輸出範例：

```json
{"robots": [{"id": 42, "name": "pocketbot1", "x": 2.5, "y": 1.0, "heading": 29.3}],
 "caps":   [{"x": 1.96, "y": 1.99, "node": [2, 2]}]}
```

`heading`：度，0 = 朝右（+x），90 = 朝畫面上方，逆時針為正。

### 要依現場調整的參數

- `robots.py` 最上面：`CELL_MM`（一格幾 mm）、`ROBOTS`（tag ID 與 tag 離地高度 mm）。填好才會做視差修正。
- `detect_caps.py` 最上面：瓶蓋大小範圍、差異門檻、白瓶蓋加權 `BRIGHT_W`。

### Marker

每台機器人貼一張 AprilTag **tag36h11**，不同機器人用不同 ID（預設 42、43）。
tag 貼在兩輪軸中點正上方、與地面平行，**tag 的上緣朝車頭**。

---

## 2. Pocketbot 韌體 `pocketbot/`

在廠商的格子導航程式（`gridnav.c`）基礎上，改成**照電腦算好的路徑一步一步走**，並支援推瓶蓋與兩台車之間的 IR 協調。

| 檔案 | 用途 |
|---|---|
| `firmware/sokoban.c`、`sokoban.h` | 車上程式：循線、數交叉點、轉彎、推瓶蓋、IR 協調 |
| `firmware/plan.h` | 路徑（由 `make_plan.py` 產生） |
| `firmware/main.c.patch` | 把開機選單的程式 1（fence）換成 Sokoban |
| `setup_firmware.py` | 把以上檔案裝進廠商韌體 |
| `make_plan.py` | 路徑 → `plan.h`；可先拍照讀出車子起點與朝向，並在電腦上模擬檢查 |
| `build.py` | 用命令列編譯與燒錄（取代 Microchip Studio） |

### 環境

- **avr-gcc**：Microchip「AVR 8-bit Toolchain」（Windows 版），把 `bin` 加進 PATH
- **avrdude**：<https://github.com/avrdudes/avrdude/releases>，加進 PATH
- 燒錄器：AVRISP mkII 相容（`-c avrispv2`）。Windows 若找不到裝置，用 Zadig 安裝 libusb-win32 / WinUSB 驅動

### 第一次設定

1. 下載廠商韌體 <https://github.com/midnightmake/pocket-bot-downloads>，把 `firmware/src` 複製到 `pocketbot/src`
2. `python setup_firmware.py`

### 每次跑新路徑

```bash
cd pocketbot
python make_plan.py --id 1 --heading N --start 0,3 --moves "N E S W"
python build.py flash          # 連不上可改慢：python build.py flash 125kHz
```

或讓相機自動讀出起點和朝向：

```bash
python make_plan.py --id 1 --cam 0 --tag 42 --moves "N N pE" --flash
```

**路徑寫法**（空白隔開）：

| 寫法 | 意思 |
|---|---|
| `N` `E` `S` `W` | 往該方向走一個交叉點 |
| `pN` `pE` `pS` `pW` | 往該方向推瓶蓋一格 |
| `sig3` | IR 廣播「我完成進度 3」 |
| `wait3` | 停下來，等另一台廣播進度 ≥ 3 |

### 在車上執行

開機選單：**短按**換程式（亮藍燈的位置 = 程式編號），**長按**超過 1 秒、放開，再按一下開始。

1. **程式 0**（line following）：在場地上跑一次，校正感測器並存進 EEPROM。Sokoban 會檢查校正值，校正失敗就改用寫死的典型值（出發前五顆亮黃燈半秒）
2. **程式 1**（Sokoban）：車子放在起點交叉點（兩輪中間對準十字中心）、車頭朝 `--heading` 的方向，開始
3. 跑的時候按按鈕 = 緊急停止

燈號：全藍 = 完成、全紅 = 被中斷、出發時紅黃閃 3 次 = 電量低於 3.8 V（建議先充電）。
行進中：青 = 轉彎、紫 = 推瓶蓋、黃 = 推完倒退。

### 讀行車紀錄（除錯用）

每趟會把出發時電壓、每段黑直條時間，和**停下前最後 5 秒**的感測器讀值存進 EEPROM：

```bash
avrdude -c avrispv2 -P usb -p m328p -B 1MHz -U eeprom:r:log.hex:i
python read_spinlog.py log.hex      # 印出電壓、每段時間，畫 spinlog.png
```

### 怎麼走（`firmware/sokoban.c`）

場地每段路是「十字 → 白 → 黑直條 → 白 → 下一個十字」，邊緣是 T 字、角落是 L 字。

- **前進一格**：數白色空隙與黑直條，中間感測器看到下一個十字前緣後，再直直開一小段到中心（距離用「走過黑直條的時間」換算，所以不受電量和車速影響）。數錯的備援：還沒數完就三顆都黑 = 已經在十字上
- **轉彎**：計時原地轉（90° = 500 ms）。轉完後**慢速出發確認方向**，直到「中間黑、左右白」穩定才恢復全速
- **掉頭**：拆成兩次 90°，中間往前補一點（抵銷原地轉時的後滑），第二次少轉一點
- **推瓶蓋**：到瓶蓋所在的交叉點後繼續循線推（修正力道減半，避免左右晃），推的時候數感測器進入了幾段黑色；
  **倒退時直直退**（倒車循線在數學上不穩定），離開同樣段數的黑色就停 → 回到交叉點中心
- **防卡死**：循線時感測器讀值 0.8 秒沒變 = 卡住，往前踢一下

主要參數都在 `sokoban.c` 最上面，每個都有註解寫怎麼調。

---

## 狀態

- [x] 鏡頭校正、場地偵測、瓶蓋偵測（實機測試通過）
- [x] 機器人 AprilTag 追蹤（合成影像測試通過，待實機）
- [x] Pocketbot 韌體可編譯、可燒錄（`build.py` 會自動在上層資料夾找 avr-gcc / avrdude）
- [x] Pocketbot 前進、轉彎、掉頭、推瓶蓋（實機測試：30 步、兩個瓶蓋的路線全部正確）
- [ ] 兩台 Pocketbot 的 IR 協調
- [ ] Petoi 追蹤（目前沒有 Petoi）
