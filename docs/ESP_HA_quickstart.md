# ESP-01S 接入 Home Assistant 快速上手

目标：在 HA 里出现一个 **LED Clock Wake 30s** 按钮；按一下，ESP-01S 通过串口给 Mega 发 `ON 30\n`，屏幕亮 30 秒。

> 先说明：ESP-01S 只负责 WiFi 和串口桥，不直接驱动屏幕。Mega 必须烧录带 `Serial1` 命令解析的 `LED_Clock_Festival.ino`，否则 ESP 发了命令屏幕也不会响应。

---

## 0. 你需要准备

- ESP-01S（1MB Flash）
- **3.3V** USB-TTL，或 ESP-01S 专用 CH340 下载器（WGSd CH340C 那款可以直接插模块）
- AMS1117-3.3 **模块**（不是裸 SOT-223 芯片），100µF + 100nF 电容
- 1kΩ、2kΩ、10kΩ 电阻若干
- 2.4GHz WiFi（ESP-01S 不支持 5GHz）

---

## 1. 先烧 ESP-01S（不要接 Mega）

### 1.1 装 ESPHome

- HA OS / Supervised：**设置 → 加载项 → ESPHome → 安装 → 启动 → 打开 Web UI**。
- HA Container / Core（没有加载项）：在 Windows 电脑上装 ESPHome：

```powershell
py -m pip install esphome
esphome dashboard tools
```

然后浏览器打开 `http://localhost:6052`。

### 1.2 填 secrets

在 ESPHome 配置目录（HA 加载项的 `/config/esphome/`，或电脑上的 `tools/`）新建 `secrets.yaml`（模板见 [secrets.example.yaml](../tools/secrets.example.yaml)）：

```yaml
wifi_ssid: "你的2.4G WiFi名"
wifi_password: "你的WiFi密码"
api_encryption_key: "把这里替换成32字节Base64密钥"
ota_password: "自己设一个OTA密码"
```

生成 API 密钥（Windows PowerShell）：

```powershell
[Convert]::ToBase64String((1..32 | ForEach-Object { [byte](Get-Random -Maximum 256) }))
```

或者让 ESPHome 新建设备时自动生成，再复制到 `secrets.yaml`。

### 1.3 新建设备

ESPHome Web UI：

1. **New Device** → 名称 `led-clock-bridge` → **ESP8266** → board 选 `esp01_1m`。
2. 生成后点 **Edit**，把内容替换成 [esp01s_mega_bridge.yaml](../tools/esp01s_mega_bridge.yaml)（保留你自己的 `secrets.yaml`）。
3. 点 **Install**。

### 1.4 接线烧录

用 **3.3V** 下载器，把 ESP-01S 插上：

| 下载器 | ESP-01S |
|---|---|
| 3V3 | 3V3 / VCC |
| GND | GND |
| TX | RXD |
| RX | TXD |

- WGSd CH340C 这类带自动下载电路的，直接插模块、USB 连电脑，点 Install 即可。
- 普通 USB-TTL：`GPIO0` 接 GND，`RST` 碰一下 GND 再松开，进入下载模式；上传完断开 GPIO0-GND，复位。
- **烧录时不要同时接 Mega 5V / AMS1117**，只由下载器供电。

如果 ESPHome 加载项看不到 USB 串口（HA 在虚拟机/另一台机器），选 **Manual download** 生成 `.bin`，再用 ESPHome Web（web.esphome.io）或 `esptool` 从 Windows 烧：

```powershell
py -m esptool --chip esp8266 --port COMx --baud 115200 write_flash 0x0 led-clock-bridge.bin
```

---

## 2. 在 HA 里添加

1. 烧录完，拔下下载器，给 ESP 接 3.3V（先不接 Mega 也可以）。
2. ESP 连上 WiFi 后，HA 通常会自动弹出 **发现 ESPHome 设备**；点 **配置 / 添加**。
3. 没自动发现：**设置 → 设备与服务 → 添加集成 → ESPHome**，主机填 `led-clock-bridge.local`（或 ESP 的 IP），再填 `api_encryption_key`。

> 本版 ESPHome 配置已内置 SNTP（`Asia/Shanghai`），每天 04:00 自动向 Mega 发一次 `SYNC`；设备页还有 **LED Clock Sync Now** 按钮，可手动补一次。这样即使 HA 在周六 00:00–00:30 维护，第二天仍会校时。
4. 设备页会出现 **LED Clock Wake 30s** 按钮。先点一下测试：
   - 如果 ESP 已接 Mega 且 Mega 烧了新固件，屏幕应亮 30 秒；
   - 没接 Mega 时，只能看到 ESP 的日志/按键事件。

---

## 3. 再接 Mega

断电后接线：

| ESP-01S | Mega |
|---|---|
| TXD | D19 (RX1) |
| RXD | D18 (TX1) 经 **1kΩ**，RXD 再经 **2kΩ** 到 GND |
| GND | GND |
| 3V3 / CH_PD | AMS1117 3.3V |

- ESP 的 3.3V 由 AMS1117 模块提供：`IN+ → Mega 5V`，`IN− → GND`，`OUT+ → ESP 3V3/CH_PD`，`OUT− → GND`；3.3V 对 GND 并 100µF + 100nF。
- 所有 GND 共地：Mega、屏幕 5V 电源、ESP、AMS1117。
- 不要用 Mega 的 3.3V 引脚给 ESP 供电（只有约 50mA）。

---

## 4. 在 HA 里触发

最简自动化：

```yaml
alias: "LED Clock: wake 30s"
trigger:
  - platform: state
    entity_id: binary_sensor.your_motion_sensor
    to: "on"
action:
  - service: button.press
    target:
      entity_id: button.led_clock_wake_30s
mode: single
```

把触发器换成门磁、HA 仪表盘按钮、语音助手都行。`entity_id` 以设备页实际显示的为准；不同 ESPHome/HA 版本可能生成 `button.led_clock_bridge_wake_30s`。

---

## 5. 常见问题

| 现象 | 检查 |
|---|---|
| ESP 不启动 / 一直进下载 | `GPIO0` 是否还接在 GND；断开后复位 |
| 找不到 COM 口 | 装 CH340 驱动；换数据线；确认下载器是 3.3V |
| WiFi 连不上 | 只有 2.4GHz；SSID/密码；看串口日志或连 `LED-Clock-Fallback` 热点 |
| HA 发现不了 | `led-clock-bridge.local` 能否 ping；API key 是否与 YAML 一致；mDNS/防火墙 |
| HA 按了没反应 | Mega 是否烧了新固件；ESP TX→D19、D18→1k→ESP RX；2k 下拉；共地；波特率 115200 |
| 右上角 ESP 灯红 | Mega 还没收到过 ESP 的 Serial1 命令；检查 TX/RX 接线、共地和 115200 波特率，并上传带 `PING` 心跳的 `tools/esp01s_mega_bridge.yaml`。启动时的 AT 探测只用于原厂 AT 固件，ESPHome 由命令自动识别；不需要时可把 `ESP_PROBE` 改 0 |
| 屏幕亮一下又灭 | `ON 30` 到期；或日程/PIR 覆盖；看串口 `Screen : on/off` |
