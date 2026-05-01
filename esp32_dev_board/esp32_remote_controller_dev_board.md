# ESP32 遥控器开发板

## 主控

- 直接选用 `n16r8_dev_board.png` 开发板作为主控核心
- 开发板已自带基础供电、USB 转串口与下载支持电路
- 整机仅通过开发板板载 `Type-C` 供电

## 1. 左右摇杆

- 左摇杆 `VRX` → `GPIO1`
- 左摇杆 `VRY` → `GPIO2`
- 右摇杆 `VRX` → `GPIO5`
- 右摇杆 `VRY` → `GPIO4`

## 2. 8 个按键输入（`74HC165`）

- 使用 `1` 片 `74HC165` 读取 `8` 个按键：`UP / DOWN / LEFT / RIGHT / A / B / X / Y`
- `74HC165_PL` → `GPIO13`
- `74HC165_CP` → `GPIO14`
- `74HC165_Q7` → `GPIO15`
- `74HC165` 建议工作在 `3.3V`
- 每个按键独立接入 `74HC165`，不再使用矩阵扫描
- 每路输入需要确定默认电平，建议采用上拉输入、按下接地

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

## 5. 扩展排针与预留 IO

- `GPIO6`：空闲，插针引出
- `GPIO8`：空闲，插针引出
- `GPIO40`：麦克风预留
- `GPIO41`：扬声器预留
- `GPIO42`：空闲，插针引出

建议做成 `2 x 8Pin` 扩展排针，将当前空闲 IO 与关键信号一并引出：

| Pin | 排 1 | 排 2 |
|:---:|------|------|
| 1 | `GPIO6` | `GPIO40` |
| 2 | `GPIO8` | `GPIO41` |
| 3 | `GPIO42` | `3.3V` |
| 4 | `GPIO13` (`74HC165_PL`) | `3.3V` |
| 5 | `GPIO14` (`74HC165_CP`) | `GPIO3` |
| 6 | `GPIO15` (`74HC165_Q7`) | `GND` |
| 7 | `GND` | `GND` |
| 8 | `GND` | `GND` |

> 右摇杆 `VRX` 已改用 `GPIO5`，避免占用 `GPIO3` 这一 `Strapping Pin`；`GPIO13/14/15` 虽已接入本方案，仍可引出作调试测试点，不建议在不改原设计的情况下并接其他有源外设。



## 附录

### 器件

- 输入：`2` 个霍尔摇杆、`8` 个按键（经 `1` 片 `74HC165` 读取）、`2` 个肩键 `L1 / R1`
- 显示：`2.4` 寸 `MSP2402`，集成 `IPS / Touch / SD`
