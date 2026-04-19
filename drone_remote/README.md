# ESP32 四轴 ESP-NOW 遥控示例

同一套源码可同时用于遥控端和接收端。当前版本已经支持：

- 双摇杆读取
- `armed` 电机总使能开关
- `throttle / yaw / pitch / roll` 四通道发送
- 四轴 X 架构混控
- `pitch / roll` 姿态闭环控制（自稳）
- `pitch / roll` 级联控制：外环角度、内环角速度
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

- 左摇杆 X → GPIO32，表示 `yaw`
- 左摇杆 Y → GPIO33，表示 `throttle`
- 右摇杆 X → GPIO34，表示 `roll`
- 右摇杆 Y → GPIO35，表示 `pitch`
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

## 姿态闭环控制

- 接收端使用 MPU6050 的 `pitchDeg / rollDeg` 做姿态估计
- 右摇杆 `pitch / roll` 先转换成目标姿态角，再由接收端闭环控制
- 默认满杆目标角约为 ±12°
- 控制器更接近开源飞控的常见做法：
    - 外环：角度误差 -> 目标角速度
    - 内环：角速度 PID -> 电机修正量
- 大角度误差时会自动增强响应，小角度时保持更柔和
- `yaw` 仍然保持开环，直接参与混控
- 油门低于起控阈值时不介入姿态闭环，避免地面抖动
- 从 `kControlMinThrottle` 到 `kControlFullThrottle` 会平滑拉起姿态控制强度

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
    ├── attitude_controller.cpp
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
- `receiver/attitude_controller.*`：维护级联姿态控制（角度外环 + 角速度内环）。
- `receiver/control_receiver.*`：维护控制包接收、IMU 更新与电机输出。
