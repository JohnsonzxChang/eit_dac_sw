# EIT DAC — AD9959 4-Channel DDS Controller (ESP32)

ESP32 通过 GPIO bit-bang 控制 AD9959 四通道 DDS，WiFi/UDP 远程配置频率与幅值。

## Pin Map

### SPI 控制信号

| 功能 | ESP-IDF GPIO | ESP32-WROOM Pin | AD9959 信号 | AD9959 Pin |
|------|-------------|-----------------|-----------|------------|
| 时钟 | GPIO18 | Pin 30 | SCLK | Pin 48 |
| 数据0 | GPIO23 | Pin 37 | SDIO_0 | Pin 50 |
| 数据1 | GPIO19 | Pin 31 | SDIO_1 | Pin 51/52 |
| 片选 | GPIO5 | Pin 29 | CS̄ | Pin 47 |
| 锁存 | GPIO12 | Pin 14 | I/O_UPDATE | Pin 46 |
| 复位 | 未接 (-1) | — | MASTER_RESET | Pin 3 |

### AD9959 固定接线（非 ESP32 控制）

| AD9959 信号 | AD9959 Pin | 接法 | 说明 |
|-----------|------------|------|------|
| SDIO_3 | Pin 53 | 接 GND | 1/2-bit 模式必须接地 |
| PWR_DWN_CTL | Pin 4 | 接 GND | 无内部上下拉，必须外接 |
| P0~P3 | Pin 40~43 | 接 GND | Profile 选择，固定 Profile 0 |
| DVDD_I/O | Pin 49 | 接 3.3V | SPI 电平参考 |
| REF_CLK | Pin 23 | 25 MHz 振荡器 | 参考时钟输入 |
| CLK_MODE_SEL | Pin 24 | 依晶振类型 | HIGH=晶体, LOW=外部振荡器 |
| DAC_RSET | Pin 17 | 1.91kΩ → AGND | DAC 满量程电流设定 |
| LOOP_FILTER | Pin 27 | 0Ω+680pF → AVDD | PLL 环路滤波器 |
| SYNC_CLK | Pin 54 | 输出 | SYSCLK/4 = 125 MHz |

### 模拟开关 (ADG658 + SN74LVC1G139) × 2 组

两组相同架构的 24-to-1 开关（MUX A / MUX B），每组 3 片 ADG658 通过 SN74LVC1G139 片选。

**MUX A**

| 功能 | ESP-IDF GPIO | ESP32-WROOM Pin | 目标芯片信号 |
|------|-------------|-----------------|-------------|
| 译码 A | GPIO17 | Pin 28 | SN74LVC1G139 A |
| 译码 B | GPIO16 | Pin 27 | SN74LVC1G139 B |
| A0 | GPIO4 | Pin 26 | ADG658 A0 |
| A1 | GPIO13 | Pin 16 | ADG658 A1 |
| A2 | GPIO14 | Pin 13 | ADG658 A2 |

**MUX B**

| 功能 | ESP-IDF GPIO | ESP32-WROOM Pin | 目标芯片信号 |
|------|-------------|-----------------|-------------|
| 译码 A | GPIO27 | Pin 12 | SN74LVC1G139 A |
| 译码 B | GPIO26 | Pin 11 | SN74LVC1G139 B |
| A0 | GPIO25 | Pin 10 | ADG658 A0 |
| A1 | GPIO33 | Pin 9 | ADG658 A1 |
| A2 | GPIO32 | Pin 8 | ADG658 A2 |

每组 SN74LVC1G139 的 Y0~Y2 接各 ADG658 的 EN̄，Y3 悬空。

### 注意事项

- **GPIO12** 是 ESP32 strapping pin（flash 电压选择），上电时必须为 LOW，不可加上拉
- **MASTER_RESET** 未接，靠 POR 上电复位；代码通过模式恢复（2-bit + 1-bit 双写 CSR）处理未知状态
- **DVDD_I/O (Pin 49)** 必须接 3.3V，决定 SPI I/O 电平

## UDP 控制协议

端口 5005，ASCII 文本格式：

```
FREQ,<ch>,<hz>      ch=1~4, hz=浮点频率 (0~250MHz)
AMP,<ch>,<asf>       ch=1~4, asf=0~1023 (10-bit)
PHASE,<ch>,<pow>     ch=1~4, pow=0~16383 (14-bit)
```

响应：`OK,...` 或 `ERR,...`

## PC 控制端

```bash
cd pc_ctrl
python eit_dac_gui.py
```
