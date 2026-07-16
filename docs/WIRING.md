# 接線指南 (Wiring)

> 所有 GPIO 腳位都定義在 [`include/config.h`](../include/config.h)，標示 `TODO(user)`
> 的數值請依你的實際板子與接線修改。以下為預設值。

## 系統方塊圖

```
                +-------------------+
   MPU6050 <--> |     ESP32-S3      | ---- STEP/DIR ----> TMC2209 (L) --> NEMA17 (左)
   (I2C)        |  DevKitC-1        | ---- STEP/DIR ----> TMC2209 (R) --> NEMA17 (右)
                +-------------------+
                        |  USB (5V, 序列埠 115200)
```

## 電源

| 元件            | 供電                                    |
|-----------------|-----------------------------------------|
| NEMA17 + TMC2209 (VM) | 馬達電源，建議 12–24V（依馬達規格） |
| TMC2209 邏輯 (VIO)    | 3.3V（與 ESP32 同電位）             |
| ESP32-S3        | USB 5V 或獨立 5V                        |
| MPU6050 (VCC)   | 3.3V                                    |

⚠️ **共地**：ESP32、兩顆 TMC2209、MPU6050 的 GND 必須全部接在一起。
⚠️ 每顆 TMC2209 的 VM 與 GND 之間務必加上 **≥100µF** 電解電容，防止插拔/驅動突波燒毀驅動板。
⚠️ 上電順序：先給馬達電源，再插 USB；下電相反。避免驅動板在無 VM 時被 STEP 訊號灌入。

## MPU6050 (I2C)

| MPU6050 | ESP32-S3 (預設)         |
|---------|--------------------------|
| VCC     | 3V3                      |
| GND     | GND                      |
| SDA     | GPIO 8  (`PIN_I2C_SDA`)  |
| SCL     | GPIO 9  (`PIN_I2C_SCL`)  |
| AD0     | GND → 位址 0x68（接 3V3 則為 0x69，改 `MPU6050_ADDR`） |

## TMC2209 (STEP/DIR 模式)

左馬達驅動：

| TMC2209 | ESP32-S3 (預設)       | 說明                         |
|---------|------------------------|------------------------------|
| EN      | GPIO 6  (`PIN_L_EN`)   | 低電位致能 (active LOW)      |
| STEP    | GPIO 4  (`PIN_L_STEP`) | 每個上升緣走一個 microstep   |
| DIR     | GPIO 5  (`PIN_L_DIR`)  | 方向                         |

右馬達驅動：

| TMC2209 | ESP32-S3 (預設)        |
|---------|-------------------------|
| EN      | GPIO 17 (`PIN_R_EN`)    |
| STEP    | GPIO 15 (`PIN_R_STEP`)  |
| DIR     | GPIO 16 (`PIN_R_DIR`)   |

其他 TMC2209 腳位：
- `VM`, `GND`：馬達電源與地。
- `OA1/OA2/OB1/OB2`：接 NEMA17 的兩相線圈（A 相、B 相各一對）。若不確定線序，用三用電表量出「同一線圈的兩條線（有導通）」。
- `MS1`, `MS2`：設定 microstepping。預設 `MICROSTEPS = 16`，對照下表設定，並讓 `config.h` 的 `MICROSTEPS` 一致：

| MS2 | MS1 | Microsteps |
|-----|-----|-----------|
| GND | GND | 8         |
| GND | VIO | 16        |
| VIO | GND | 32        |
| VIO | VIO | 64        |

- **電流上限（VREF）**：用小螺絲起子調 TMC2209 上的電位器，`I_rms ≈ VREF / (2.5 * 1.41) ...`（依模組版本，請參考你手上模組的說明）。先調小（例如 0.6–0.8A）再視發熱與扭力增加。

## NEMA17

- 標準 1.8°/步 = 200 全步/圈。若你的馬達是 0.9°（400 步/圈），請改 `MOTOR_FULL_STEPS_PER_REV`。
- 兩顆馬達在底盤上鏡像安裝，因此其中一顆的方向需反轉：預設 `R_DIR_INVERT = true`。若實際相反，改 `config.h`。

## 選用：TMC2209 UART

若要用 UART 設定電流 / StealthChop（安靜模式），把 `config.h` 的 `TMC2209_UART`
設為 `1`，接好 `PIN_TMC_UART_RX/TX`，並在 `platformio.ini` 的 `lib_deps` 加入
`teemuatlut/TMCStepper`。兩顆驅動可共用一條 UART，用 MS1/MS2 設定不同位址
（`TMC_ADDR_L / TMC_ADDR_R`）。預設關閉，純 STEP/DIR 即可運作。
