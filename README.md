# AriaKeyboard — ESP32-C3 双模电容触摸数字小键盘

基于 **ESP32-C3 + 双 MPR121** 的 21 键电容触摸数字小键盘开源硬件与固件（17 键标准数字区 + 4 键顶部宏键 `F13–F16`），支持 **BLE 蓝牙 HID** 与 **免外置元件 SoftUSB 1.1 Low-Speed 有线 HID** 双模切换、**离线/开机锂电池电量计**、**全链路 NumLock 指示灯同步**以及高信噪比防误触算法。

| PCB 布局预览 | 原理图预览 |
| :---: | :---: |
| ![PCB Layout](hardware/pcb.webp) | ![Schematic](hardware/schematic.webp) |

---

## 核心特性

- **真正双模 HID（蓝牙 BLE + 免改板有线 SoftUSB）**
  - **BLE HID**：基于 NimBLE，修复了 Arduino-ESP32 3.3.4 下重复 `0x2A4D` 报告特征注册、Report Reference 描述符读权限及空回调崩溃问题，完整支持主机 **NumLock LED 同步**、**Battery Service 电量上报**与无感回连。
  - **SoftUSB 1.1 Low-Speed HID (`VID:PID = 1209:A11A`)**：纯 IRAM 周期级 DPLL + 预编码 NRZI 波形引擎，默认自动启用 ESP32-C3 内置 USB PHY `~1.4kΩ` D- 上拉，**无需飞线/焊电阻即可即插即用**；同时支持自动探测 `IO10 ↔ D-` 可控外置 `1.5kΩ` 上拉电阻。切换回蓝牙模式时自动恢复硬件 `USB_SERIAL_JTAG` 串口。
- **65× 高信噪比电容触摸引擎**
  - 启动单次 MPR121 硬件 Auto-Config（`ACE=1, ARE=0`），24 通道基准值提升至 `~710–725`。
  - 400 kHz 突发 I2C 批量读取 + `91% / 95%` 迟滞滞回 + 对称 2 帧去抖 + 空闲缓漂追踪，连点跟手无鬼键。
  - **防整掌误触**：去抖前多键突降即刻拦截，外侧双灯 (`LED1+LED4`) 呼吸提示；全部抬手 250 ms 自动解锁，持续塌陷 6 秒自动重校准。
  - **多键交替连发（Chord Repeat）**：同时按住 2 个及以上数字键满 `260 ms` 自动按按下顺序交替连打（如 `676767...`，可通过串口 `chord on/off` 开关）。
- **实用键位与离线锂电池管理**
  - 右上角键位（原 `-` 丝印位置）重映射为 **Backspace（退格）**，日常输入更顺手。
  - 基于 `IO0` (`100kΩ / 100kΩ` 分压) 的 16 采样去极值均值 + EMA 滤波 + 12 点锂电放电曲线，支持**开机 1.8 秒电量预览**、**离线随时查电**、**≤15% / ≤10% 分级低电提醒**及 **≤3.30V 持续 10 秒自动 Deep Sleep 过放保护**。

---

## 硬件设计与引脚定义（Schematic V1.0）

嘉立创 EDA 专业版工程文件位于 [`hardware/ProPrj_触摸数字小键盘_2026-12-06.epro2`](hardware/ProPrj_触摸数字小键盘_2026-12-06.epro2)。

- **主控**：ESP32-C3 (`U6`)
- **触摸芯片**：双路 MPR121QR2 — `U1` (`0x5A`, 电极 `0–11`)、`U7` (`0x5B`, 电极 `12–20`)
- **电源管理**：`TP4056` (`U3`) 充电管理 + `AO3401A` (`Q1`) / `1N5819WS` (`D3`) 电源路径切换 + `AP2112K-3.3` (`U2`) LDO + `MSK12C02` (`SW1`) 电池拨动开关
- **接口保护**：16-pin Type-C (`USB1`) + `ESD05V14T-LC` (`D1`) TVS 保护 + `U5` 4-pin UART0 调试排针

| ESP32-C3 引脚 | 网络名 | 功能 | 硬件备注 |
| --- | --- | --- | --- |
| `IO0` | `BAT_ADC` | 锂电池电压采样 | `R11=100kΩ` / `R12=100kΩ` 分压 (`×2.0`) + `C5=100nF` |
| `IO1` | `I2C_SCL` | MPR121 I2C 时钟 (`400 kHz`) | `R13=4.7kΩ` 上拉 |
| `IO2` | `I2C_SDA` | MPR121 I2C 数据 | `R10=4.7kΩ` 上拉 |
| `IO3` | `LED_NL` | NumLock 指示灯 | `R14=1kΩ` 限流 |
| `IO4–IO7` | `LED_1–LED_4` | 顶部 4 颗宏键 / 状态指示灯 | PWM 调光，`R15–R18=1kΩ` |
| `IO9` | `IO9` | 实体 BOOT 按键 | 低电平有效 (`R8=10kΩ` 上拉) |
| `IO10` | *(预留)* | 可选 SoftUSB 可控 `1.5kΩ` 上拉 | 固件启动自动探测，未焊接时启用芯片内置 `~1.4kΩ` |
| `IO18` | `USB_D-` | USB 数据负 | USB-C 串口与 SoftUSB 复用 |
| `IO19` | `USB_D+` | USB 数据正 | USB-C 串口与 SoftUSB 复用 |
| `IO20 / IO21` | `RXD / TXD` | UART0 调试口 (`U5`) | SoftUSB 模式下的串口控制台 |

### 键位映射

| 电极编号 | 物理位置 | 默认键值 (USB HID) |
| --- | --- | --- |
| `0–3` | 第一行 | `NumLock` / `/` / `*` / `Backspace` |
| `4–7` | 第二行 | `7` / `8` / `9` / `+` |
| `8–10` | 第三行 | `4` / `5` / `6` |
| `11–14` | 第四行 | `1` / `2` / `3` / `Enter` |
| `15–16` | 第五行 | `0` / `.` |
| `17–20` | 顶部四颗宏键 (`M1–M4`) | `F13` / `F14` / `F15` / `F16` |

### 可选外置 `1.5kΩ` SoftUSB 上拉说明

标准固件已直接利用 ESP32-C3 内置 USB PHY 的 `~1.4kΩ` D- 上拉，**不焊电阻即可稳定枚举和打字**。如需针对特殊 USB Hub 进一步增强 Low-Speed 信号兼容度，可在背面模块边缘 **`U6` Pin 10 (`IO10`) 与 Pin 13 (`USB_D-`)**（同侧相邻、间距 `4.50 mm`）之间焊一颗 `1.5kΩ` 电阻：
- **SoftUSB 模式**：自动检测到电阻后由 `IO10` 输出 `3.3V` 使能上拉。
- **BLE / 下载模式**：`IO10` 保持高阻输入，完全不影响 Type-C 烧录。
- *切勿将 `1.5kΩ` 直接永久焊在 `USB_D-` 与 `3.3V` 之间，否则会破坏 Full-Speed USB-C 烧录通信。*

---

## 操作手势与指示灯说明

### 快捷手势（离线同样生效）

| 功能 | 触发方式 | 反馈效果 |
| --- | --- | --- |
| **查看电量（离线可用）** | 长按 **`M1 + M2`** `1 秒`，或短按 **`BOOT (IO9)`** | 4 颗顶部灯亮起 `1–4` 格（25% / 50% / 75% / 100%），`<15%` 时 LED1 闪烁 |
| **切换模式 (`BLE ↔ USB`)** | 长按 **`M1 + M4`** `2 秒`，或长按 **`BOOT (IO9)`** `2 秒` | 进度条走满 → 模式扫灯 → 自动重启切换 |
| **重新校准触摸基准** | 长按 **`M2 + M3`** `2 秒`（随后松手） | 波浪扫灯 → 双闪确认 |
| **清除蓝牙配对信息** | 同时长按 **`M1+M2+M3+M4`** `3 秒`，或长按 **`BOOT (IO9)`** `5 秒` | 四闪确认 → 进入慢呼吸广播 |

### 指示灯状态一览

| 灯光表现 | 含义 |
| --- | --- |
| 开机左 → 右扫灯 + 1.8 秒电量条 | 启动进入 **BLE 蓝牙模式** |
| 开机中间 ↔ 两侧扫灯 + 1.8 秒电量条 | 启动进入 **SoftUSB 有线模式** |
| 缓慢呼吸 | BLE 未配对 / 广播等待配对 |
| 较快脉冲呼吸 | BLE 正在回连已配对主机 |
| 交替成对闪烁 (`LED1,3` ↔ `LED2,4`) | SoftUSB 等待 USB 主机枚举 |
| 双闪（BLE）/ 三闪（USB） | 连接 / 枚举成功，可正常输入 |
| 单颗 `LED1–LED4` 点亮 | 对应宏键 `M1–M4` 按下 |
| 外侧双灯 (`LED1+LED4`) 呼吸 | 触发防手掌误触锁定（抬手即解锁） |
| 每 10 秒 `LED1` 轻闪两下 | 低电量提示 (`≤ 15%`) |
| 每 3 秒 `LED1` 快闪三下 | 极低电量警报 (`≤ 10%`) |
| 急促连闪 5 次后熄灭 | 过放保护 (`≤ 3.30V` 持续 10 秒)，已进入 Deep Sleep (`~5 µA`) |

---

## 串口控制台命令 (`115200 baud`)

- **BLE 模式**：通过 Type-C 虚拟串口（如 `/dev/ttyACM0`）连接。
- **SoftUSB 模式**：通过板载 `U5` UART0 排针连接。

```text
help                   - 查看全部命令
status                 - 查看当前模式、连接状态、电量、24 路触摸基准与灵敏度
mode ble | mode usb    - 切换蓝牙 / SoftUSB 模式并重启
cal                    - 重新校准触摸基准
sens <press> <release> - 调整按下/释放阈值百分比并存入 NVS（默认: sens 91 95）
chord on | chord off   - 开关多键交替连发（676767...）
bat                    - 立即采样电池 ADC 并点亮 4 灯电量条
usbdiag                - 输出上一次 SoftUSB 的 RTC 跨重启诊断记录（含 EP1 统计）
debug on | debug off   - 开关 500ms 实时触摸原始值输出
unpair                 - 清除全部 BLE 绑定并重新广播
reset                  - 恢复出厂 NVS 配置并重启
```

---

## 项目结构

```text
├── hardware/
│   ├── ProPrj_触摸数字小键盘_2026-12-06.epro2  # 嘉立创 EDA 专业版完整工程（原理图 + PCB）
│   ├── schematic.webp                          # 原理图预览
│   └── pcb.webp                                # PCB 布局预览
├── include/
│   ├── BoardConfig.h       # 引脚定义、分压参数、触摸阈值与 HID 键位表
│   ├── SettingsStore.h     # NVS 持久化存储（模式、灵敏度、连发开关等）
│   ├── BatteryMonitor.h    # IO0 锂电池 ADC 电量计与过放关机检测
│   ├── TouchMatrix.h       # 双 MPR121 高信噪比自配置、去抖、防误触引擎
│   ├── KeyboardLEDs.h      # 非阻塞 PWM 状态灯与电量/手势叠加层
│   ├── HidTransport.h      # 统一 HID 传输抽象接口
│   ├── BleTransport.h      # BLE HID 传输层与 NimBLE 绑定管理
│   ├── SoftUsbTransport.h  # 纯 IRAM Low-Speed SoftUSB 1.1 HID 协议栈
│   └── SerialConsole.h     # USB-CDC / UART0 交互式命令行
├── src/
│   ├── main.cpp
│   ├── SettingsStore.cpp
│   ├── BatteryMonitor.cpp
│   ├── TouchMatrix.cpp
│   ├── KeyboardLEDs.cpp
│   ├── BleTransport.cpp
│   ├── SoftUsbTransport.cpp
│   └── SerialConsole.cpp
├── lib/
│   └── ESP32-BLE-Keyboard/ # 内置并修复 ESP32-C3 NimBLE 与 NumLock LED 同步
└── platformio.ini
```

---

## 编译与烧录

使用 PlatformIO 构建并上传：

```bash
~/.platformio/penv/bin/pio run
~/.platformio/penv/bin/pio run -t upload
```

> **烧录提示**：
> - 若当前处于 **SoftUSB 模式**，直接长按 `M1 + M4` 2 秒切回 BLE 模式，串口 (`/dev/ttyACM0`) 会自动恢复。
> - 当电池拨动开关 `SW1` 处于 `ON` 时，插拔 USB 不会让 ESP32-C3 断电；如需强制进入 ROM 下载模式，请**按住 `IO9 (BOOT)` 的同时点按一下 `EN (RESET)`**。
