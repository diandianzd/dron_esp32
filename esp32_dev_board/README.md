# ESP32 遥控器开发板

## 主控

- 直接选用 `n16r8_dev_board.png` 开发板作为主控核心
- 开发板已自带基础供电、USB 转串口与下载支持电路
- 整机仅通过开发板板载 `Type-C` 供电

## 1. 左右摇杆

- 左摇杆 `VRX` → `GPIO1`
- 左摇杆 `VRY` → `GPIO2`
- 右摇杆 `VRX` → `GPIO3`
- 右摇杆 `VRY` → `GPIO4`

## 2. 8 个按键矩阵

- `ROW0` → `GPIO5`
- `ROW1` → `GPIO6`
- `COL0` → `GPIO8`
- `COL1` → `GPIO35` ⚠️ 仅输入
- `COL2` → `GPIO36` ⚠️ 仅输入
- `COL3` → `GPIO37` ⚠️ 仅输入
- 按键布局：方向键 `UP / DOWN / LEFT / RIGHT` + 功能键 `A / B / X / Y`
- 每个矩阵按键串联一只防鬼键二极管，器件选用 `1N4148` / `1N4148WS`
- ⚠️ `COL1–COL3` 使用 `GPIO35/36/37`（N16R8 仅可输入），需**外加 `10kΩ` 上拉电阻到 `3.3V`**

## 3. 2 个独立按键

- `L1` → `GPIO16`
- `R1` → `GPIO17`

## 4. LCD 模块（IPS / Touch / SD / 背光）

### LCD / IPS 显示

- `LCD_DC` → `GPIO9`
- `LCD_CS` → `GPIO10`
- `LCD_MOSI` → `GPIO11`
- `LCD_SCK` → `GPIO12`
- `LCD_MISO` → `GPIO7`
- `LCD_RST` → `GPIO18`
- `LCD_BL_PWM` → `GPIO21`


### Touch

- `T_CLK` → 共用 `GPIO12`
- `T_DIN` → 共用 `GPIO11`
- `T_DO` → 共用 `GPIO7`
- `T_CS` → `GPIO38`
- `T_IRQ` → `GPIO39`

### SD 卡

- `SD_SCK` → 共用 `GPIO12`
- `SD_MOSI` → 共用 `GPIO11`
- `SD_MISO` → 共用 `GPIO7`
- `SD_CS` → `GPIO47`


> `MSP2402` 的 `LCD / Touch / SD` 共用同一组 `SPI`：`GPIO11(MOSI)`、`GPIO12(SCK)`、`GPIO7(MISO)`。

## 5. 麦克风、扬声器与剩余 IO 预留排针

- `GPIO13`：预留（全功能 I/O，ADC2_CH2，TOUCH13）
- `GPIO14`：预留（全功能 I/O，ADC2_CH3，TOUCH14）
- `GPIO15`：预留（全功能 I/O，ADC2_CH4）
- `GPIO40`：麦克风预留
- `GPIO41`：扬声器预留
- `GPIO42`：剩余 `IO` 预留

> `GPIO35/36/37`（N16R8 仅输入）已分配给按键矩阵 `COL1–COL3`，腾出全功能 `GPIO13/14/15` 用于预留。

建议做成 `3 x 6Pin` 单排插针（6 信号 + `3.3V` + `GND` + 备用）：

| Pin | 排 1 | 排 2 | 排 3 |
|:---:|------|------|------|
| 1 | `GPIO13` | `GPIO40` | `3.3V` |
| 2 | `GPIO14` | `GPIO41` | `3.3V` |
| 3 | `GPIO15` | `GPIO42` | `GND` |
| 4 | — | — | `GND` |
| 5 | — | — | `GND` |
| 6 | — | — | `GND` |



-------------- 附录 --------------


## 开发板板载占用

- 电源灯：不占 `GPIO`
- 串口 `TX / RX` 指示灯：占用下载串口
- 板载 `RGB` 灯：占用 `GPIO48`
- `GPIO19 / GPIO20`：开发板原生 `USB`
- `GPIO43 / GPIO44`：下载调试串口
- `GPIO45 / GPIO46`：不接外设

## 输入器件

- 2 个霍尔摇杆 `huoer.png`
- 【10 只】轻触按键，其中 `8` 只组成 `2 x 4` 按键矩阵，按游戏手柄布局分为方向键 `UP / DOWN / LEFT / RIGHT` 与功能键 `A / B / X / Y`
- 【2 只】独立按键：肩键 `L1 / R1`
- 按键矩阵每个按键串联一只小信号二极管，选用 `1N4148` / `1N4148WS`
- 如统一采购，可继续选用 `B3F-1050` 象牙白色 0.98N `[6x6x7.3mm 方头]`

## 显示器件

- 2.4 寸 IPS 显示器 `ScreenShot_2026-04-26_131844_930.png` / `MSP2402_SIZE.png`
- 集成 `IPS` 显示、`Touch`、`SD` 卡接口
