# ESP32 遥控器开发板

## 原理图文件

- `esp32_dev_board_block_schematic.drawio`：开发板框图草案
- `esp32_dev_board_schematic.drawio`：更详细的原理图草案，按 KiCad 风格页面布局整理，已补 GPIO 编号和推荐器件型号

## GPIO 最终分配（可落板版）

- `GPIO0`：BOOT
- `GPIO1`：左摇杆 `VRX`
- `GPIO2`：左摇杆 `VRY`
- `GPIO3`：右摇杆 `VRX`
- `GPIO4`：右摇杆 `VRY`
- `GPIO7`：电池电压检测
- `GPIO9`：LCD `DC`
- `GPIO10`：LCD `CS`
- `GPIO11`：LCD `MOSI`
- `GPIO12`：LCD `SCK`
- `GPIO15`：按键 `KEY1`
- `GPIO16`：按键 `KEY2`
- `GPIO17`：按键 `KEY3`
- `GPIO18`：LCD `RST`
- `GPIO21`：LCD 背光 `PWM`
- `GPIO38`：按键 `KEY4`
- `GPIO39`：麦克风预留信号
- `GPIO40`：扬声器预留信号
- `GPIO43`：串口下载 `TX`
- `GPIO44`：串口下载 `RX`
- `GPIO48`：用户 LED

## 保留 / 避让

- `GPIO19 / GPIO20`：预留原生 USB
- `GPIO45 / GPIO46`：避免接外设
- `GPIO43 / GPIO44`：固定给下载调试

## 主控

- 使用 `esp32-s3-n16r8.png` 板子

## 输入器件

- 2 个霍尔摇杆 `huoer.png`
- 【4 只】`B3F-1050` 象牙白色 0.98N `[6x6x7.3mm 方头]`

## 显示器件

- 2.4 寸 IPS 显示器 `ScreenShot_2026-04-26_131844_930.png` / `MSP2402_SIZE.png`
- 屏幕背光驱动
- 背光方案：直供 or 三极管 / MOS 控背光

## 电源部分

- 3.3V 稳压
- Type-C 9pin 母座
- Type-C CC 电阻
- 去耦电容
- ESD / 保险丝
- 单节锂电充电芯片
- 充电状态指示灯
- 锂电池座 / JST
- 电池电量检测

## 下载与启动

- CH340 USB 转串口模块
- EN / BOOT / RST
- 自动下载电路

## 音频预留

- 麦克风：只预留 CPU 管脚插针，不做额外前端处理
- 扬声器：只预留 CPU 管脚插针，不做额外功放处理

## 指示与灯效

- 电源指示灯
- 一个用户 LED

## 待确认

- 是否保留独立麦克风插座
- 是否保留独立扬声器插座
