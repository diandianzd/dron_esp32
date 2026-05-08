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

独立按键：

- `L1` -> `GPIO16`
- `R1` -> `GPIO17`
- `L2` -> `GPIO35`
- `R2` -> `GPIO0`

## 运行

1. 打开这个项目目录
2. 选择 PlatformIO 环境 `joy_display_demo`
3. 编译并烧录
4. 串口监视器波特率 `115200`

## 说明

- 触摸和 SD 目前只做 `CS` 拉高，避免共用 SPI 时互相干扰
- `R2` 复用 `GPIO0`，这是 ESP32-S3 的启动配置脚；如果在上电或复位瞬间按住 `R2`，开发板可能进入下载模式
- 背光当前直接全亮，后面要做游戏菜单时再接入 PWM 呼吸或亮度控制
- 当前默认方向已调整为 `180°`，对应 [esp32_dev_board/joy/src/main.cpp](esp32_dev_board/joy/src/main.cpp#L17) 的 `kDefaultRotation = 3`
- 这块板子使用 `CH343P` 做 USB 转串口，所以当前项目默认走 `UART0` 串口下载和串口监视，不启用 ESP32-S3 原生 USB CDC
- 当前默认使用 `software SPI` 作为白屏规避方案；实测这套板子在 `hardware SPI` 路径下能启动但屏幕可能白屏

## 调试提示

- 上电后背光会先闪两次，这是最基础的背光通路自检
- 串口会输出 `[lcd]` 开头的日志，方便确认程序是否正常跑到屏幕初始化
- 屏幕会先跑一轮 `黑 / 白 / 红 / 绿 / 蓝` 冒烟测试，再进入循环色彩展示
- 之后还会自动跑 `4 个 rotation 方向测试` 和 `网格测试`，用于判断方向、分辨率和局部绘图是否正常
- 串口会额外打印 `RDMODE / RDMADCTL / RDPIXFMT / RDSELFDIAG` 等寄存器回读值，可用于判断 LCD 是否真的响应 SPI 命令
- 如果背光亮了但屏幕一直白屏或黑屏，优先排查 `LCD_CS / LCD_DC / LCD_RST / SPI` 连线
- 如果完全不亮，优先排查背光 MOSFET 方向、`GPIO21` 到栅极的连接，以及 `BL_A / BL_K` 供电
