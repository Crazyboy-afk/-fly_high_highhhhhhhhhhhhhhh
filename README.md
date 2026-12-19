# PIC18F4520 藍牙遙控無人機

> 微控制器期末專題｜第 11 組

## 一、專題動機

在微控制器課程的實驗中，我們學習了許多微控制器的周邊元件及運作原理，其中最令我們感興趣的是馬達控制。雖然課堂實驗主要使用 180 度伺服馬達，但這並不阻礙我們探索飛行控制的興趣。

因此，我們希望透過自行製作無人機，結合課堂所學的硬體與軟體知識，實現小時候操作遙控飛機的夢想，同時加深對微控制器及嵌入式系統的理解。

## 二、專題介紹

本專題使用兩顆 PIC18F4520，分別作為遙控器端（Controller）與無人機端（Drone），透過 HC-05 藍牙模組進行無線通訊。

使用者可以透過電腦鍵盤、實體按鈕及 ADC 可變電阻控制馬達輸出，並透過 PCA9685 產生四路獨立的 PWM 訊號，控制四顆 8520 空心杯馬達。

另外，透過 MPU6050 取得機身姿態資訊，搭配互補濾波器及 PD 控制器，實現單軸橫滾（Roll）平衡輔助。

目前版本主要用於固定測試架上的馬達控制與姿態修正實驗。

---

## 三、專題功能

- [x] HC-05 藍牙無線通訊
- [x] UART 雙向資料傳輸
- [x] PuTTY 鍵盤即時控制
- [x] 實體按鈕控制
- [x] 外部中斷 Interrupt
- [x] 按鈕去彈跳 Debounce
- [x] 長按按鈕連續控制
- [x] ADC 可變電阻控制
- [x] 四顆馬達同步控制
- [x] 四顆馬達獨立控制
- [x] PWM Duty Cycle 調整
- [x] MPU6050 姿態感測
- [x] Roll 自動平衡輔助
- [x] CRC-8 ADC 封包錯誤檢查
- [x] 藍牙通訊逾時停機
- [x] UART 即時狀態回傳

---

## 四、系統架構

```mermaid
flowchart TD
    A[電腦 PuTTY] -->|UART| D[遙控器 PIC18F4520]
    B[實體按鈕] -->|Interrupt| D
    C[可變電阻] -->|ADC| D

    D -->|UART| E[HC-05 Master]
    E <-->|Bluetooth| F[HC-05 Slave]
    E -->|UART 狀態回傳| A

    F <-->|UART| G[無人機 PIC18F4520]

    G <-->|I2C| H[MPU6050]
    G -->|I2C| I[PCA9685]

    I -->|PWM CH0| J[MOSFET 1]
    I -->|PWM CH1| K[MOSFET 2]
    I -->|PWM CH14| L[MOSFET 3]
    I -->|PWM CH15| M[MOSFET 4]

    J --> N[Motor 1]
    K --> O[Motor 2]
    L --> P[Motor 3]
    M --> Q[Motor 4]
```

---

## 五、硬體設備

| 元件 | 數量 | 用途 |
|---|---:|---|
| PIC18F4520 | 2 | 遙控器與無人機主控制器 |
| HC-05 | 2 | 藍牙無線通訊 |
| PCA9685 | 1 | 產生多通道 PWM 訊號 |
| MPU6050 | 1 | 加速度及角速度感測 |
| 8520 空心杯馬達 | 4 | 提供動力 |
| MOSFET | 4 | 馬達功率控制 |
| 二極體 | 4 | 馬達反向感應電壓保護 |
| 可變電阻 | 1 | ADC 油門控制 |
| 按鈕 | 3 | 增加、減少及停止 |
| LED | 2 | 系統狀態顯示 |
| USB-TTL | 1 | 電腦串列通訊 |
| 鋰電池 | 依需求 | 系統供電 |
| 升壓模組 | 依需求 | 電源電壓轉換 |

---

## 六、開發環境

| 項目 | 使用工具 |
|---|---|
| Microcontroller | PIC18F4520 |
| IDE | MPLAB X IDE |
| Compiler | XC8 |
| Programmer | PICkit 3 |
| Language | C |
| Terminal | PuTTY |
| Clock Frequency | 8 MHz |
| UART Baud Rate | 9600 |
| Data Bits | 8 |
| Stop Bits | 1 |
| Parity | None |
| Flow Control | None |

---

## 七、專案檔案

```text
Drone/
├── README.md
├── controller_v4.c
├── drone_v4.c
└── command_map_v4.png
```

| 檔案名稱 | 功能 |
|---|---|
| [controller_v4.c](./controller_v4.c) | 遙控器端程式碼 |
| [drone_v4.c](./drone_v4.c) | 無人機端程式碼 |
| [command_map_v4.png](./command_map_v4.png) | 按鍵指令對照圖 |
| README.md | 專題說明文件 |

---

## 八、硬體接線

### 8.1 遙控器端 Controller

| 功能 | PIC 腳位 | Pin | 連接位置 |
|---|---|---:|---|
| 增加按鈕 | RB0 / INT0 | 33 | Button → GND |
| 減少按鈕 | RB1 / INT1 | 34 | Button → GND |
| 停止按鈕 | RB2 / INT2 | 35 | Button → GND |
| ADC | RA0 / AN0 | 2 | 可變電阻中間腳 |
| LED | RD3 | 22 | LED 串聯限流電阻 |
| UART TX | RC6 | 25 | HC-05 RXD |
| UART RX | RC7 | 26 | USB-TTL TX |
| VDD | VDD | 11、32 | 電源正極 |
| VSS | VSS | 12、31 | GND |

### 按鈕接線

```text
RB0 (Pin 33) ─── Button 1 ─── GND
RB1 (Pin 34) ─── Button 2 ─── GND
RB2 (Pin 35) ─── Button 3 ─── GND
```

程式已啟用 PORTB Internal Pull-up。

- 未按下時為 HIGH。
- 按下時為 LOW。
- 使用下降緣觸發外部中斷。
- 使用 Timer0 處理按鈕去彈跳及長按功能。

### ADC 接線

```text
       VDD
        │
    ┌───┴───┐
    │ 可變電阻│
    └───┬───┘
        │
       GND

中間滑動端 ─── RA0 (Pin 2)
```

### USB-TTL 接線

| USB-TTL | 連接位置 |
|---|---|
| TX | PIC RC7（Pin 26） |
| RX | 遙控器 HC-05 TXD |
| GND | 遙控器共地 |

此接法可以透過 PuTTY 輸入指令，並接收無人機端透過藍牙回傳的資料。

若希望查看遙控器實際發送的指令，可以將 USB-TTL RX 改接到遙控器 HC-05 RXD 監聽點。

> [!IMPORTANT]
> 不可將 USB-TTL TX 與 HC-05 TXD 同時接到 PIC RC7，以避免兩個輸出端產生衝突。各模組之間須確認邏輯電壓相容。

### 8.2 無人機端 Drone

| 功能 | PIC 腳位 | Pin | 連接位置 |
|---|---|---:|---|
| I2C SCL | RC3 | 18 | PCA9685、MPU6050 SCL |
| I2C SDA | RC4 | 23 | PCA9685、MPU6050 SDA |
| UART TX | RC6 | 25 | HC-05 RXD |
| UART RX | RC7 | 26 | HC-05 TXD |
| LED | RD3 | 22 | 馬達狀態指示燈 |
| VDD | VDD | 11、32 | 電源正極 |
| VSS | VSS | 12、31 | GND |

### I2C Address

| 裝置 | 7-bit Address |
|---|---|
| PCA9685 | 0x40 |
| MPU6050 | 0x68 |

### 8.3 馬達配置

```text
                FRONT
                  ↑

       M1                   M2
      CH0                  CH1
         ╲                ╱
          ╲              ╱
           ╲            ╱
            ┌──────────┐
            │   PIC    │
            │ PCA9685  │
            │ MPU6050  │
            └──────────┘
           ╱            ╲
          ╱              ╲
         ╱                ╲
       M4                   M3
      CH15                 CH14
```

| 馬達 | 位置 | PWM Channel |
|---|---|---|
| Motor 1 | 左前 | CH0 |
| Motor 2 | 右前 | CH1 |
| Motor 3 | 右後 | CH14 |
| Motor 4 | 左後 | CH15 |

---

## 九、按鍵與指令對照表

![無人機按鍵與指令對照表](./command_map_v4.png)

所有鍵盤指令皆採用單一字元輸入，英文字母大小寫皆可，透過遙控器操作時不需要按下 Enter。

### 9.1 實體按鈕控制

| 按鈕 | 對應指令 | 功能 |
|---|---|---|
| RB0 | U | 全部馬達 Duty +5% |
| RB1 | J | 全部馬達 Duty -5% |
| RB2 | ! | 全部馬達停止 |
| RB0 + RB1 | ! | 全部馬達停止 |

- 長按按鈕約每 200 ms 執行一次。
- 放開按鈕後維持目前 Duty。
- 按下按鈕時 RD3 LED 亮起。
- 停止按鈕具有最高優先權。

### 9.2 四顆馬達同步控制

| 指令 | 功能 |
|---|---|
| `U` | 全部 Duty 增加 5 個百分點 |
| `J` | 全部 Duty 減少 5 個百分點 |
| `+` | 全部 Duty 增加 1 個百分點 |
| `-` | 全部 Duty 減少 1 個百分點 |
| `0` | 全部馬達停止 |
| `1` | Duty 10% |
| `2` | Duty 20% |
| `3` | Duty 30% |
| `4` | Duty 40% |
| `5` | Duty 50% |
| `6` | Duty 60% |
| `7` | Duty 70% |
| `8` | Duty 80% |
| `9` | Duty 90% |
| `H` | Duty 100% |
| `!` | 緊急停止 |

### 9.3 單顆馬達獨立控制

| 馬達 | PWM | 增加 5% | 減少 5% | 停止 |
|---|---|---|---|---|
| M1 | CH0 | `Q` | `A` | `Z` |
| M2 | CH1 | `W` | `S` | `X` |
| M3 | CH14 | `E` | `D` | `C` |
| M4 | CH15 | `R` | `F` | `V` |

### 9.4 模式切換與系統指令

| 指令 | 功能 |
|---|---|
| `.` | 進入 ADC 控制模式 |
| `/` | 回到手動控制模式 |
| `M` | 切換 Roll 自動平衡輔助 |
| `I` | 查詢機身姿態資訊 |
| `P` | 查詢四顆馬達 Duty |
| `T` | 測試藍牙及 PCA9685 |
| `K` | Keep Alive 心跳訊號 |
| `!` | 緊急停止 |

切換 ADC 或手動模式時，系統會先停止全部馬達並退出橫滾輔助。

---

## 十、系統運作原理

### 10.1 外部中斷 Interrupt

遙控器使用 PIC18F4520 的三組外部中斷接收按鈕訊號。

| Interrupt | Pin | 功能 |
|---|---|---|
| INT0 | RB0 | 增加 Duty |
| INT1 | RB1 | 減少 Duty |
| INT2 | RB2 | 停止馬達 |

當按鈕被按下時，下降緣觸發中斷服務程序 ISR，記錄按鈕事件，再由主程式負責 UART 傳輸。

### 10.2 Timer0

Timer0 提供約 1 ms 的系統計時基準。

| 功能 | 時間 |
|---|---:|
| 系統計時基準 | 1 ms |
| 按鈕去彈跳 | 20 ms |
| 長按重複觸發 | 200 ms |
| ADC 取樣週期 | 250 ms |
| Keep Alive | 1000 ms |
| 通訊逾時 | 4000 ms |

### 10.3 ADC 類比數位轉換

使用 PIC18F4520 的 10-bit ADC 讀取可變電阻電壓。

ADC 數值範圍為 0～1023。

將 ADC 數值轉換為 PWM Duty Cycle。

$$
Duty = \frac{ADC}{1023} \times 100\%
$$

| ADC Value | Duty Cycle |
|---:|---:|
| 0 | 0% |
| 256 | 25% |
| 512 | 50% |
| 767 | 75% |
| 1023 | 100% |

每次取樣會讀取八筆 ADC 數據並計算平均值，以降低類比訊號雜訊造成的影響。

#### ADC 操作流程

1. 輸入 `.` 進入 ADC 模式。
2. 將可變電阻旋轉至最低。
3. 等待系統回傳 `ADC ARMED`。
4. 旋轉可變電阻控制四顆馬達的基準 Duty。
5. 輸入 `/` 停機並回到手動模式。

當 ADC 數值小於或等於 10 時，系統將其視為零油門。

### 10.4 PWM 馬達控制

本專題使用 PCA9685 產生四路獨立的 PWM 訊號。

PCA9685 具有 12-bit PWM 解析度，共有 4096 個計數位置。

一般 Duty Cycle 的轉換公式如下。

$$
PWM = \frac{Duty}{100} \times 4096
$$

| Duty Cycle | PWM Count |
|---:|---:|
| 0% | FULL OFF |
| 25% | 1024 |
| 50% | 2048 |
| 75% | 3072 |
| 100% | FULL ON |

PCA9685 使用 Prescale = 3，在標稱 25 MHz 內部時脈下，PWM 頻率約為 1526 Hz。

PWM 訊號經由 MOSFET 控制馬達供電，使馬達輸出隨 Duty Cycle 改變。

---

## 十一、藍牙通訊機制

### 11.1 UART 傳輸

遙控器端與無人機端使用 UART 搭配 HC-05 進行無線資料傳輸。

```text
Keyboard / Button / ADC
           ↓
    Controller PIC
           ↓
         UART
           ↓
     HC-05 Master
           ↓
       Bluetooth
           ↓
     HC-05 Slave
           ↓
         UART
           ↓
       Drone PIC
           ↓
        PCA9685
           ↓
         Motor
```

### 11.2 一般指令格式

一般控制指令使用 ASCII 字元傳送。

```text
U\r\n
J\r\n
P\r\n
T\r\n
```

遙控器會自動加入 CRLF，因此使用者不需要手動按下 Enter。

緊急停止指令 `!` 可以中斷尚未完成的封包。

### 11.3 ADC 封包格式

```text
ADC:0714*47
```

| 欄位 | 說明 |
|---|---|
| ADC: | 封包識別字 |
| 0714 | ADC 原始數值 |
| * | 資料與校驗碼分隔符號 |
| 47 | CRC-8 校驗碼 |

### 11.4 CRC-8 錯誤檢查

為避免 ADC 傳輸過程中的資料錯誤，系統使用 CRC-8 進行封包檢查。

| 參數 | 數值 |
|---|---|
| Polynomial | 0x07 |
| Initial Value | 0x00 |
| CRC Length | 8 bits |
| Data Length | 8 ASCII bytes |

無人機端收到 ADC 封包後，會重新計算 CRC-8，並與接收到的校驗碼比較。

若校驗碼不一致，則忽略該筆封包。

一般單字控制指令沒有額外附加 CRC。

### 11.5 Keep Alive

當使用者沒有輸入任何指令時，遙控器在手動模式下會定期傳送心跳訊號。

```text
K
K
K
```

ADC 模式則透過有效的 ADC 封包維持連線。

當無人機有馬達輸出或控制模式啟用時，若約 4 秒內沒有收到有效的維持通訊訊號，系統會嘗試停止全部馬達。

```text
LINK TIMEOUT: STOP
```

### 11.6 ACK 與回傳機制

無人機端在執行控制指令後，會透過 UART 及藍牙回傳目前的系統狀態。

本版本未實作逐筆 ACK 確認及自動重新傳送機制。

PCA9685 與 MPU6050 的 I2C 通訊則具有 ACK/NACK 檢查。

---

## 十二、姿態感測與自動平衡

### 12.1 MPU6050

MPU6050 提供三軸加速度計及三軸陀螺儀資料。

本專題主要使用以下數據。

| 參數 | 用途 |
|---|---|
| AY | Y 軸加速度 |
| AZ | Z 軸加速度 |
| GX | X 軸角速度 |

### 12.2 Complementary Filter

使用互補濾波器結合加速度計與陀螺儀資料，降低瞬間雜訊及積分漂移對姿態估計的影響。

$$
\theta_{acc} = atan2(A_y,A_z)
$$

$$
\theta = \alpha(\theta_{prev}+\omega\Delta t)
+(1-\alpha)\theta_{acc}
$$

其中角度與角速度使用一致的角度單位。

### 12.3 PD Controller

根據目前機身的橫滾角度與角速度計算修正量。

$$
Correction = -K_p\theta-K_d\omega
$$

| Parameter | Value |
|---|---:|
| Kp | 10 |
| Kd | 2 |
| 最大修正量 | ±350 PWM Counts |

透過左右兩側馬達的 Duty 差異，產生橫滾方向的修正力矩。

### 12.4 姿態查詢

輸入 `I` 後，系統會讀取姿態資訊。

首次使用時需要保持機身水平靜止，等待感測器校正完成。

```text
ATTITUDE CALIBRATING: KEEP LEVEL STILL
ATTITUDE ON
```

回傳範例：

```text
ROLL:2.5 deg GYRO:1.2 dps PD:-27.4 AUTO:OFF
```

| 欄位 | 說明 |
|---|---|
| ROLL | 機身橫滾角度 |
| GYRO | 機身角速度 |
| PD | 控制器修正量 |
| AUTO | 自動平衡輔助狀態 |

### 12.5 自動平衡模式

輸入 `M` 切換橫滾平衡輔助。

啟用前須完成感測器校正、保持機身水平靜止，並確認馬達輸出為零。

啟用成功：

```text
ROLL BENCH ON: ZERO THROTTLE; NO OE
```

再次輸入 `M` 後關閉輔助並停止馬達。

```text
ROLL CONTROL OFF: STOP
```

目前僅實作 Roll 軸修正，尚未包含 Pitch、Yaw 及高度控制。

---

## 十三、UART 回傳畫面

### 系統啟動

```text
DRONE READY
PCA9685 READY
M1:0%  M2:0%  M3:0%  M4:0%
```

### 通訊測試

輸入 `T`：

```text
BLUETOOTH OK
PCA9685 OK
M1:0%  M2:0%  M3:0%  M4:0%
```

### 同步控制

輸入 `2`：

```text
M1:20%  M2:20%  M3:20%  M4:20%
```

輸入 `U`：

```text
M1:25%  M2:25%  M3:25%  M4:25%
```

### 獨立控制

接著輸入 `Q`：

```text
M1:30%  M2:25%  M3:25%  M4:25%
```

### ADC 控制

```text
ADC MODE: SET KNOB TO ZERO
ADC ARMED
ADC:512 THROTTLE:50%
M1:50%  M2:50%  M3:50%  M4:50%
```

### 停止馬達

輸入 `0`：

```text
STOP
M1:0%  M2:0%  M3:0%  M4:0%
```

以上為預期回傳範例。Duty 代表成功寫入 PCA9685 的 PWM 設定值，並非馬達實際測量的 RPM。

---

## 十四、錯誤處理機制

| 回傳訊息 | 說明 |
|---|---|
| `PWM NOT READY` | PWM 控制器尚未完成初始化 |
| `PCA9685 NOT READY` | PCA9685 尚未就緒 |
| `UART ERROR: STOP` | UART 接收發生錯誤 |
| `LINK TIMEOUT: STOP` | 通訊逾時 |
| `MPU ERROR: ATTITUDE OFF` | MPU6050 通訊異常 |
| `ROLL DATA STALE: STOP` | 姿態資料更新逾時 |
| `KEEP LEVEL AND STILL` | 機身尚未保持水平靜止 |
| `PRESS M AFTER CALIBRATION` | 等待校正完成後重新輸入 M |
| `STOP MOTORS FIRST` | 需要先停止馬達 |
| `STOP FAILED: CUT POWER` | 軟體停機失敗，須立即切斷馬達電源 |

---

## 十五、使用方式

### Step 1：建立專案

使用 MPLAB X IDE 建立兩個獨立的 PIC18F4520 專案。

- Controller Project
- Drone Project

### Step 2：燒錄程式

分別加入以下檔案。

- 遙控器端：`controller_v4.c`
- 無人機端：`drone_v4.c`

使用 XC8 編譯，並透過 PICkit 3 燒錄至對應的 PIC18F4520。

每個專案只保留一份包含 main() 的程式。

### Step 3：藍牙連線

確認兩個 HC-05 已完成配對，並進入一般資料傳輸模式。

### Step 4：開啟 PuTTY

```text
Connection Type    : Serial
Speed              : 9600
Data Bits          : 8
Stop Bits          : 1
Parity             : None
Flow Control       : None
Local Echo         : Force Off
Local Line Editing : Force Off
```

### Step 5：功能測試

先拆除螺旋槳並斷開馬達電源，確認通訊與控制訊號。

依序輸入以下指令。

| 順序 | 指令 | 預期結果 |
|---|---|---|
| 1 | T | 確認藍牙及 PCA9685 |
| 2 | P | 查詢目前 Duty |
| 3 | U | 四顆 Duty 增加 5% |
| 4 | Q | 第一顆 Duty 增加 5% |
| 5 | 0 | 全部 Duty 歸零 |
| 6 | I | 確認姿態感測資訊 |

---

## 十六、課程技術應用

| 課程內容 | 專題應用 |
|---|---|
| GPIO | 按鈕輸入、LED 顯示 |
| External Interrupt | 實體按鈕觸發 |
| Timer | 系統計時、去彈跳、通訊逾時 |
| ADC | 可變電阻油門控制 |
| UART | 電腦與藍牙通訊 |
| I2C | PCA9685、MPU6050 |
| PWM | 馬達輸出控制 |
| Interrupt Service Routine | 即時事件處理 |
| CRC | ADC 傳輸錯誤檢查 |
| Complementary Filter | 姿態估計 |
| PD Controller | 橫滾平衡輔助 |

---

## 十七、未來改進方向

- 完善 Pitch 與 Yaw 姿態控制。
- 加入高度感測與定高功能。
- 加入完整的 ACK 與封包重傳機制。
- 改善電源穩定性與抗雜訊能力。
- 加入獨立硬體馬達停止保護。
- 優化機身重量及結構。
- 開發圖形化遙控與監控介面。

---

## 十八、安全注意事項

> [!WARNING]
> 本專題目前為固定測試架實驗版本，尚未完成完整飛行驗證。
>
> - 測試程式及接線時請先拆除螺旋槳。
> - 馬達須透過適當的 MOSFET 驅動電路控制。
> - 不可直接使用 PIC 或 PCA9685 訊號腳供應馬達電流。
> - 確認各模組的供電電壓及邏輯電位相容。
> - 目前 USE_PCA_OE 設定為 0，I2C 發生故障時，軟體停機可能失效。
> - 請保留可直接切斷馬達電源的方式。

---

## 第 11 組 微控制器期末專題

**PIC18F4520 Bluetooth Controlled Drone**
