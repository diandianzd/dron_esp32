# joy

给 `esp32_dev_board` 新建的一个独立 PlatformIO 小项目。

当前先做最小屏幕点亮 demo：

- 屏幕型号按 `MSP2402 / ILI9341` 处理
- 使用 `esp32_dev_board` 上的新接线
- 上电后先点亮背光
- 屏幕循环展示几组纯色与简单色条

## 引脚映射

基于底板文档中的新连线：

- `LCD_DC` -> `GPIO9`
- `LCD_CS` -> `GPIO10`
- `LCD_MOSI` -> `GPIO11`
- `LCD_SCK` -> `GPIO12`
- `LCD_MISO` -> `GPIO7`
- `LCD_RST` -> `GPIO18`
- `LCD_BL_PWM` -> `GPIO21`
- `T_CS` -> `GPIO38`
- `SD_CS` -> `GPIO8`

## 运行

1. 打开这个项目目录
2. 选择 PlatformIO 环境 `joy_display_demo`
3. 编译并烧录
4. 串口监视器波特率 `115200`

## 说明

- 触摸和 SD 目前只做 `CS` 拉高，避免共用 SPI 时互相干扰
- 背光当前直接全亮，后面要做游戏菜单时再接入 PWM 呼吸或亮度控制
- 如果屏幕方向不对，可以改 `src/main.cpp` 里的 `tft.setRotation(1)`
- 这块板子使用 `CH343P` 做 USB 转串口，所以当前项目默认走 `UART0` 串口下载和串口监视，不启用 ESP32-S3 原生 USB CDC
