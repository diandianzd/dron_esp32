# ESP32 四轴 ESP-NOW 遥控示例

同一套源码可同时用于遥控端和接收端。当前版本已经支持：

- 双摇杆读取
- `armed` 电机总使能开关
- `throttle / yaw / pitch / roll` 四通道发送
- 四轴 X 架构混控
- `pitch / roll` 姿态闭环控制（自稳）
- `pitch / roll` 级联控制：外环角度、内环角速度
- `yaw` 角速度闭环控制
- 遥控端 `pitch / roll` 防抖与曲线平滑
- 遥控设定值平滑、陀螺低通、输出斜坡限制
- 接收端状态机与更接近开源飞控的混控限幅处理
- 长按微调按钮后，使用右摇杆做四电机平衡偏置微调
- 微调值保存在遥控器端，下次上电自动恢复
- 失联自动停机

## PlatformIO 环境

- `sender`：发送端
- `receiver`：接收端

默认环境是 [platformio.ini](platformio.ini#L7) 的 `receiver`。

## 烧录方式

发送端：

- 选择 `sender` 环境编译/烧录

接收端：

- 选择 `receiver` 环境编译/烧录

两者共用同一个入口，但角色逻辑已经拆分到独立目录，区别仍然只在 `platformio.ini` 里的 `build_flags`：

- `DEVICE_ROLE_SENDER=1` -> 遥控端
- `DEVICE_ROLE_SENDER=0` -> 被控端

## 推荐接线

### 遥控端 ESP32

为避免 Wi‑Fi 与 ADC2 冲突，4 路摇杆模拟量全部接 ADC1：

- 左摇杆模块已逆时针旋转 90° 安装：
    - 摇杆 `X` 引脚 → GPIO34，逻辑上表示 `throttle`
    - 摇杆 `Y` 引脚 → GPIO35，逻辑上表示 `yaw`
- 右摇杆模块已逆时针旋转 90° 安装：
    - 摇杆 `X` 引脚 → GPIO32，逻辑上表示 `pitch`
    - 摇杆 `Y` 引脚 → GPIO33，逻辑上表示 `roll`
- 总使能按钮 → GPIO25
- 微调按钮 → GPIO26

按钮接法：

- 按钮一端接 GPIO
- 按钮另一端接 GND
- 软件内部使用 `INPUT_PULLUP`
- 所以“按下”是低电平

摇杆供电：

- `VCC` 接 `3V3`
- `GND` 接 `GND`

### 接收端 ESP32 / ESC

- GPIO25 → 电机 1，前左
- GPIO26 → 电机 2，前右
- GPIO27 → 电机 3，后左
- GPIO14 → 电机 4，后右

### 接收端 ESP32 / MPU6050

- MPU6050 `VCC` → ESP32 `3V3`
- MPU6050 `GND` → ESP32 `GND`
- MPU6050 `SCL` → ESP32 `GPIO22`
- MPU6050 `SDA` → ESP32 `GPIO21`
- MPU6050 `INT` → 当前可不接

## 控制语义

- `armed`：电机是否允许输出
- `throttle`：整体油门
- `yaw`：原地转向
- `pitch`：前后俯仰
- `roll`：左右横滚

默认摇杆模式为 `Mode 2`：

- 左摇杆上下 = `throttle`
- 左摇杆左右 = `yaw`
- 右摇杆上下 = `pitch`
- 右摇杆左右 = `roll`

虽然两个摇杆模块都左转了 90°，软件已经按当前接线做了坐标补偿，所以操作语义仍然保持不变。

## 姿态闭环控制

- 接收端使用 MPU6050 的 `pitchDeg / rollDeg` 做姿态估计
- 右摇杆 `pitch / roll` 先转换成目标姿态角，再由接收端闭环控制
- 遥控端会先对 `pitch / roll` 做小幅抖动抑制，再做曲线与时间常数平滑，减小中位附近抖动和突变
- 默认满杆目标角约为 ±12°
- 控制器更接近开源飞控的常见做法：
    - 外环：角度误差 -> 目标角速度
    - 内环：角速度 PID -> 电机修正量
- `yaw` 不做航向保持，而是做目标角速度闭环，更接近常见手动飞行手感
- 大角度误差时会自动增强响应，小角度时保持更柔和
- 油门低于起控阈值时不介入姿态闭环，避免地面抖动
- 从 `kControlMinThrottle` 到 `kControlFullThrottle` 会平滑拉起姿态控制强度
- 摇杆目标值会先做平滑，陀螺角速度会先做低通，电机输出也会做斜坡限制，以减小起转抖动
- 电机混控不再只做逐电机硬裁剪，而会先做控制量压缩与整体平移，尽量保留姿态控制权
- 超过 30° 时接收端会先按倾角逐步限功率，超过 40° 才会在低通与持续时间防抖后强制停机，避免机体震动瞬时误触发

### 如果飞行时左右摇晃

这通常是 `roll` 环过激、陀螺噪声偏大，或电机推力不一致导致的。当前默认参数已经做了更保守处理：

- 降低 `pitch / roll` 最大目标角
- 降低外环 `Angle -> Rate` 增益
- 降低内环 `Rate PID` 的 `P / I`
- 略微增加 `D` 与导数滤波
- 增加设定值和平滑滤波时间常数

如果仍有左右摆振，优先继续调整这些参数：

- `app::attitude::kRollAngleToRateKp`
- `app::attitude::kRollRateKp`
- `app::attitude::kRollRateKi`
- `app::attitude::kGyroRateFilterTimeConstantSec`
- `app::attitude::kPitchRollSetpointTimeConstantSec`

经验上：

- 快速来回摆振：先降 `kRollRateKp`
- 慢速左右晃：再降 `kRollRateKi`
- 摇杆一动就过冲：再增大 `kPitchRollSetpointTimeConstantSec`
- 抖得像噪声：再增大 `kGyroRateFilterTimeConstantSec`

## 接收端安全逻辑

- 接收端不再仅仅相信遥控端的 `armed` 位
- 只有在遥控请求上锁、IMU 正常、并且油门低于 `kArmAcceptMaxThrottle` 时，接收端才真正进入解锁状态
- 如果高油门时尝试解锁，接收端会拒绝，并在串口打印提示
- 遥控失联超过 1 秒，接收端立刻清零输出并退出解锁状态
- 接收端内部现在有 `STARTUP / READY / ARM_BLOCKED / ARMED / FAILSAFE` 状态，更接近开源飞控状态机

## 微调逻辑

- 上电默认 `disarmed`
- 短按总使能按钮：切换 `armed / disarmed`
- 长按微调按钮约 800ms：进入微调状态
- 微调按钮快速连续短按 3 次：重置已保存的微调配置
- 微调状态下，右摇杆不再发送普通 `pitch / roll`
- 改为调整四个电机的 `motorTrim`

微调规则：

- 右摇杆上 / 下：调整前后电机平衡
- 右摇杆左 / 右：调整左右电机平衡
- 松开微调按钮：退出微调状态
- 微调值会保存到遥控器端 NVS，重新上电后自动恢复
- 如果 1 秒内收不到遥控器控制包，接收端会立刻停机

## 安全说明

- 首次测试务必先拆桨
- 先观察串口输出是否正常，再连接电机
- 给接收端上电并完成 MPU6050 校准时，请保持机体静止
- 如果某个方向反了，可在 [src/common/board_pins.h](src/common/board_pins.h) 里调整 `app::sender::kInvertThrottle`、`app::sender::kInvertYaw`、`app::sender::kInvertPitch`、`app::sender::kInvertRoll`
- 如果想调整倾斜手感，可在 [src/common/board_pins.h](src/common/board_pins.h) 里修改 `app::sender::kTiltDebounceThresholdPercent`、`app::sender::kTiltCurveExpo`、`app::sender::kTiltSmoothingTimeConstantSec`
- 如果想调整倾斜保护抗震性，可在 [src/common/board_pins.h](src/common/board_pins.h) 里修改 `app::attitude::kTiltPowerLimitAngleDeg`、`app::attitude::kEmergencyStopAngleDeg`、`app::attitude::kEmergencyStopTiltFilterTimeConstantSec`、`app::attitude::kEmergencyStopDebounceMs`
- 如果偏航方向不对，通常需要调整接收端混控符号或电机旋转方向
- 若遥控端断开超过 1 秒，接收端会自动停机

## 目录拆分

```text
src/
├── main.cpp              # 仅保留 Arduino 入口
├── app/                  # 应用启动与角色分发
│   ├── application.h
│   └── application.cpp
├── common/               # 公共常量与通用配置
│   ├── app_timing.h
│   ├── board_pins.h
│   ├── device_role.h
│   ├── espnow_network.h
│   ├── math_utils.h
│   └── serial_print_utils.h
├── sender/               # 遥控端逻辑
│   ├── control_sender.h
│   └── control_sender.cpp
└── receiver/             # 接收端逻辑
    ├── attitude_controller.h
    ├── attitude    =/controller.cpp
    ├── control_receiver.h
    └── control_receiver.cpp
```

- `app/`：负责启动流程与角色分发。
- `common/device_role.h`：负责角色编译开关与设备标识。
- `common/espnow_network.h`：负责 ESP-NOW 通信常量。
- `common/board_pins.h`：负责按“遥控/姿态/电机”分组的配置常量。
- `common/math_utils.h`：负责通用数值工具。
- `common/serial_print_utils.h`：负责串口数组打印工具。
- `common/app_timing.h`：负责发送周期与超时配置。
- `sender/control_sender.*`：维护控制包发送逻辑。
- `receiver/attitude_controller.*`：维护级联姿态控制（角度外环 + 三轴角速度内环）。
- `receiver/control_receiver.*`：维护控制包接收、IMU 更新与电机输出。
