# ESP32-S3 自平衡車控制系統

以 **ESP32-S3** 為核心的兩輪自平衡車韌體：**MPU6050** 感測器融合 +
**串級 PID** 控制，兩顆 **NEMA17** 步進馬達由 **TMC2209** 以 STEP/DIR 模式驅動。

## 特色

- **感測器融合**：MPU6050 原生暫存器讀取（不需外部 IMU 函式庫）+ 互補濾波估算傾角，含陀螺儀零偏校正。
- **串級 PID**：外層速度環 → 內層角度環，另有 yaw 差速轉向。含微分於量測 (derivative-on-measurement) 與積分抗飽和。
- **步進控制**：硬體計時器 ISR + DDS 相位累加器，背景產生雙馬達 STEP 脈波；主迴路只需設定帶符號的步率 (steps/s)。
- **安全保護**：傾倒偵測斷電、自動復位、IMU 逾時保護、步率上限。
- **即時調參**：序列埠命令線上調整增益、偏移、目標速度/轉向。
- **主機端單元測試**：PID 與互補濾波為純 C++，可在 PC 上用 `pio test -e native` 驗證。

## 專案結構

```
platformio.ini        建置設定（esp32s3 + native 測試環境）
include/
  config.h            << 所有腳位、機械、增益、安全參數（先改這裡）
  imu.h  filter.h  pid.h  motor.h
src/
  main.cpp            狀態機 + 控制迴圈 + 序列命令
  imu.cpp             MPU6050 驅動 + 傾角估算
  filter.cpp          互補濾波（純運算，可測）
  pid.cpp             PID（純運算，可測）
  motor.cpp           TMC2209 STEP/DIR + 計時器 ISR 步波產生
test/test_control/    native 單元測試
docs/
  WIRING.md           接線與電源
  TUNING.md           PID 調參步驟與序列命令
```

## 快速開始

1. 安裝 [PlatformIO](https://platformio.org/)（VS Code 擴充或 `pip install platformio`）。
2. 依你的硬體修改 [`include/config.h`](include/config.h) 中標示 `TODO(user)` 的項目
   （腳位、microstep、方向、平衡偏移等），並參考 [docs/WIRING.md](docs/WIRING.md) 接線。
3. 建置並燒錄：
   ```bash
   pio run                 # 編譯
   pio run -t upload       # 燒錄
   pio device monitor -b 115200
   ```
4. 依 [docs/TUNING.md](docs/TUNING.md) 進行**方向驗證**與 **PID 調參**（務必先架空輪子）。

## 主機端測試（免硬體）

```bash
pio test -e native
```

驗證 PID（比例、輸出/積分限幅、零 dt、微分不受設定點跳變影響）與互補濾波行為。

## 控制架構

```
目標速度 ─►( 速度環 PID )─► 傾角設定點 ─►( 角度環 PID )─► 輪子步率 ─► TMC2209
                                                │
MPU6050 ─► 互補濾波 ─► 傾角/角速度 ────────────┘（回授）
```

詳見 [docs/TUNING.md](docs/TUNING.md)。

## 安全提醒

- 調參與首次上電務必**架空輪子**並備妥電源開關；Kp/Kd 過大時馬達會劇烈抖動。
- 所有 GND 必須共地；TMC2209 的 VM 需並電容，切勿在無馬達電源時對驅動板灌 STEP。
- `config.h` 內所有增益為**起始佔位值**，需依實際車體調整。
