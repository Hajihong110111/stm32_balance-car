# 两轮自平衡小车

[观看实车演示](演示视频.mp4) · [阅读技术报告 PDF](docs(含技术报告&学习笔记)/学习笔记与技术报告/技术报告/两轮自平衡车技术报告.pdf) · [查看学习笔记](docs(含技术报告&学习笔记)/学习笔记与技术报告/学习笔记/学习笔记_渲染版.md) · [实车工程](projects/balance_f103_model_TB6612/)

小车用 STM32F103C8T6 读取 MPU6050 和双轮编码器，通过 TB6612FNG 驱动两台直流减速电机。手机端 Pilot 可以调整控制参数、查看实时波形，也可以在小车保持平衡时控制前进、后退和转向。

## 资料导航

| 想看什么 | 文件 | 内容 |
| --- | --- | --- |
| 项目演示 | [实车视频](演示视频.mp4) | 查看小车实际运行情况 |
| 设计与实验 | [PDF](docs(含技术报告&学习笔记)/学习笔记与技术报告/技术报告/两轮自平衡车技术报告.pdf) · [Word](docs(含技术报告&学习笔记)/学习笔记与技术报告/技术报告/两轮自平衡车技术报告_学习笔记版.docx) | 硬件选型、控制方案、实测波形与实验结论 |
| 学习过程 | [渲染版](docs(含技术报告&学习笔记)/学习笔记与技术报告/学习笔记/学习笔记_渲染版.md) · [原稿](docs(含技术报告&学习笔记)/学习笔记与技术报告/学习笔记/学习笔记_原稿.md) | PID、互补滤波、蓝牙通信、制板与调试复盘 |
| 源码讲解 | [工程总览](docs(含技术报告&学习笔记)/讲解/00_工程总览.md) · [分模块讲解](docs(含技术报告&学习笔记)/讲解/) | 按主循环、外设驱动、控制算法和通信协议阅读代码 |
| 硬件检查 | [TB6612 引脚图](docs(含技术报告&学习笔记)/hardware/TB6612_BluePill引脚引出图.md) · [焊接检测指南](docs(含技术报告&学习笔记)/hardware/驱动板焊接检测指南.md) | 对照主控引脚、驱动接口和板卡测点 |

在 VS Code 中打开笔记，按 `Ctrl+Shift+V` 预览公式、表格和 Mermaid 步骤图。复制资料时请保留笔记同目录的图片和技术报告的 `fig/` 文件夹。离线阅读报告可直接打开 PDF。

## 小车怎样保持平衡

车身前倾时，直立环让车轮向前追。如果此时没有前进指令，而车轮持续向前加速，速度环就会调低目标倾角，让车身逐步回正、减速。两个环分工如下。

| 控制环 | 更新周期 | 反馈 | 输出 |
| --- | --- | --- | --- |
| 速度外环 PI | 20 ms | 左右轮平均转速 | 叠加到机械平衡角上的倾角修正量 |
| 直立内环 PID | 5 ms | 融合角与俯仰角速度 | 双轮共同的 PWM 指令 |

控制程序以轮速和姿态为反馈。松开摇杆后速度请求回零，小车仍会移动轮子维持平衡，停车位置可能与出发位置不同。

- **姿态估计**　启动时静止标定陀螺仪零偏，运行中通过互补滤波估算俯仰角。
- **遥控与调参**　左杆控制前后速度，右杆控制差速转向。串口终端可查询参数，停机后可调整两环增益和机械平衡角，按需保存到 Flash。
- **状态保护**　上电默认待机。遥控运动请求超过 350 ms 未刷新时撤销请求，平衡控制继续工作。倾角越界或平衡中姿态失效时锁停。
- **显示与记录**　OLED 显示姿态、轮速、PWM 和状态。Pilot 可查看波形并导出 CSV。

## 硬件设计

| 模块 | 选型与配置 |
| --- | --- |
| 主控 | STM32F103C8T6，72 MHz |
| 姿态传感器 | MPU6050，I²C2，量程 ±2 g、±500 °/s |
| 电机与编码器 | MG513P30-12V，减速比 1∶30，13 线霍尔编码器，四倍频后每轮转一圈计 1560 次 |
| 电机驱动 | 实车使用 TB6612FNG，另保留 DRV8701E 工程 |
| 显示 | SSD1306 OLED，128 × 64，软件 I²C |
| 通信 | HC-05 接 USART1，9600 波特。TB6612 工程中 PA2、PA3 用作电机方向控制 |
| 电源 | TPS54302 将 12 V 降至 5 V，AMS1117 再将 5 V 降至 3.3 V |

## 软件结构

实车使用 [TB6612 工程](projects/balance_f103_model_TB6612/)。[DRV8701 工程](projects/balance_f103_model_DRV8701/) 保留了 DRV8701E 方案和 USART2 的 VOFA+ 波形输出。

| TB6612 工程入口 | 主要内容 |
| --- | --- |
| [主循环](projects/balance_f103_model_TB6612/Core/Src/main.c) · [配置](projects/balance_f103_model_TB6612/Config/config.h) | 外设初始化、任务调度和控制周期 |
| [姿态解算](projects/balance_f103_model_TB6612/Control/attitude.c) · [PID](projects/balance_f103_model_TB6612/Control/pid.c) · [平衡控制](projects/balance_f103_model_TB6612/Control/balance.c) | 互补滤波、双环计算、差速输出和状态机 |
| [外设驱动](projects/balance_f103_model_TB6612/BSP/) · [蓝牙收发](projects/balance_f103_model_TB6612/BSP/hc05.c) · [参数存储](projects/balance_f103_model_TB6612/BSP/flash_store.c) | 传感器采样、串口命令、遥控帧和 Flash 读写 |
| [Android 遥控端](projects/balance_f103_model_TB6612/remote-android/) | 双摇杆、终端和波形显示 |
| [主机测试](projects/balance_f103_model_TB6612/tests/) · [调试工具](projects/balance_f103_model_TB6612/tools/) | 回归测试与数据采集 |

## 实测记录

[测试资料目录](docs(含技术报告&学习笔记)/evidence/) 保留了不同开发阶段的记录和截图。查看数据时，请结合各次试验的硬件版本、控制参数和测试条件。

| 阶段 | 记录 |
| --- | --- |
| 基础外设 | [串口与心跳灯](docs(含技术报告&学习笔记)/evidence/D1_实测记录.md) · [调度器与 VOFA+ 波形](docs(含技术报告&学习笔记)/evidence/D3_实测记录.md) |
| 控制与测速 | [PID 单测](docs(含技术报告&学习笔记)/evidence/D4_实测记录.md) · [编码器测速与校准](docs(含技术报告&学习笔记)/evidence/D5_实测记录.md) |
| 姿态估计 | [互补滤波](docs(含技术报告&学习笔记)/evidence/D7_实测记录.md) · [MPU 轴映射修正](docs(含技术报告&学习笔记)/evidence/MPU轴映射修正_实测验证.md) |
| 驱动验证 | [驱动修复后的上板记录](docs(含技术报告&学习笔记)/evidence/驱动修复_上板验证.md) |

## 编译固件

准备 STM32CubeCLT、CMake、Ninja 和 Arm GNU 工具链，确认相关命令可在终端调用。从仓库根目录执行以下命令。

```bash
cd projects/balance_f103_model_TB6612
cmake --preset Debug
cmake --build build/Debug
```

编译产物为 `build/Debug/balance_f103_model.elf`。如需编译 DRV8701 版本，将第一行的目录替换为 `projects/balance_f103_model_DRV8701`。以上命令只编译固件，下载到主控需另用 ST-LINK。
