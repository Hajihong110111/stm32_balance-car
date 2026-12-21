# 两轮自平衡小车

基于 STM32F103C8T6 的两轮自平衡小车。包含完整的嵌入式工程、硬件设计参数、调试数据与实测记录。

## 项目简介

小车以 MPU6050 采集姿态、霍尔编码器采集轮速，通过串级 PID 控制两个直流减速电机维持直立，支持蓝牙在线调参与手机双摇杆遥控。硬件采用模块化设计，电机驱动可在 TB6612 与 DRV8701 之间切换。

## 主要功能

- 姿态采集：MPU6050（I²C，上电零偏标定）+ 互补滤波解算倾角
- 运动控制：直立环 PD + 速度环 PI 串级，5ms 控制周期
- 测速：霍尔编码器四倍频，PPR=1560
- 调试接口：HC05 蓝牙命令（起停、在线调参、Flash 保存、静止重校、满速测试）；VOFA+ 波形输出（USART2，D1 工程）
- 蓝牙遥控：手机双摇杆 App 通过 A5/5A 二进制帧控制速度与转向，带失联回零保护
- 人机界面：OLED 中文仪表盘，一页显示倾角、轮速、PWM 与状态
- 保护：倾角超限保护、上电默认停止、参数掉电不丢失

## 硬件设计

| 模块 | 选型 |
|---|---|
| 主控 | STM32F103C8T6（Blue Pill，72MHz）|
| 姿态传感器 | MPU6050（I²C2，DLPF 44Hz，±500dps）|
| 电机 | MG513P30-12V，减速比 1:30，13 线霍尔编码器 |
| 电机驱动 | TB6612FNG / DRV8701E（编译期切换）|
| 显示 | SSD1306 OLED 128×64（软件 I²C）|
| 通信 | HC05 蓝牙（USART1 9600）、USB-TTL（USART2 115200）|
| 电源 | 12→5V TPS54302 Buck + 5→3.3V AMS1117 LDO |

硬件设计参数与引脚分配见 `方案总览.md`，接线图与焊接检测指南见 `docs/hardware/`。

## 软件结构

```
projects/
├── balance_f103_model_TB6612/   # TB6612FNG 驱动版本（实车最终使用）
│   ├── BSP/           # 外设驱动：电机、编码器、MPU6050、OLED、蓝牙、Flash 存储、遥测
│   ├── Control/       # 控制算法：PID、姿态解算、平衡控制
│   ├── App/           # 通信协议
│   ├── Config/        # 周期与功能宏配置
│   ├── Core/          # CubeMX 生成的 HAL 初始化（用户代码在 USER CODE 区）
│   ├── Drivers/       # STM32 HAL 库
│   ├── tests/         # 主机侧回归测试（姿态、PID、IMU 与遥控）
│   ├── tools/         # PD 参数采集脚本
│   ├── remote-android/# 手机双摇杆遥控 App 源码
│   └── cmake/         # 工具链配置
└── balance_f103_model_D1/       # DRV8701E 驱动版本（保留工程，支持 VOFA+ 波形）
```

两个工程共用同一套控制与应用层结构；实车最终使用 `balance_f103_model_TB6612`。

## 实测数据

`docs/evidence/` 保存各阶段的测试数据与截图：

| 测试项 | 记录 |
|---|---|
| 串口 printf 与心跳灯 | `D1_实测记录.md` |
| 调度器与 VOFA+ 波形 | `D3_实测记录.md` |
| PID 算法单测 | `D4_实测记录.md` |
| 编码器测速与校准 | `D5_实测记录.md` |
| 互补滤波效果 | `D7_实测记录.md` |
| 姿态轴映射修正 | `MPU轴映射修正_实测验证.md` |
| 驱动修复后的上板验证 | `驱动修复_上板验证.md` |

`docs/讲解/` 提供各模块的原理与代码说明，适合初次接触 HAL 库的读者。

## 编译与烧录

环境：STM32CubeCLT（含 CMake、Ninja、arm-none-eabi-gcc）+ VS Code + ST-Link。

```bash
cd projects/balance_f103_model_TB6612
cmake --preset Debug
cmake --build build/Debug
# 产物：build/Debug/balance_f103_model.elf
```

`balance_f103_model_D1` 使用同样的构建命令。

