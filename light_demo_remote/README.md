# ESP-NOW 单工程示例

同一套源码可同时用于遥控端和被控端。

## PlatformIO 环境

- `remote`：发送端
- `receiver`：接收端

## 烧录方式

发送端：

- 选择 `remote` 环境编译/烧录

接收端：

- 选择 `receiver` 环境编译/烧录

两者共用同一个入口，但角色逻辑已经拆分到独立目录，区别仍然只在 `platformio.ini` 里的 `build_flags`：

- `DEVICE_ROLE_REMOTE=1` -> 遥控端
- `DEVICE_ROLE_REMOTE=0` -> 被控端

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
│   └── espnow_network.h
├── remote/               # 遥控端逻辑
│   ├── control_sender.h
│   └── control_sender.cpp
└── receiver/             # 接收端逻辑
    ├── control_receiver.h
    └── control_receiver.cpp
```

- `app/`：负责启动流程与角色分发。
- `common/device_role.h`：负责角色编译开关与设备标识。
- `common/espnow_network.h`：负责 ESP-NOW 通信常量。
- `common/board_pins.h`：负责引脚定义。
- `common/app_timing.h`：负责发送周期与超时配置。
- `remote/control_sender.*`：维护控制包发送逻辑。
- `receiver/control_receiver.*`：维护控制包接收逻辑。
