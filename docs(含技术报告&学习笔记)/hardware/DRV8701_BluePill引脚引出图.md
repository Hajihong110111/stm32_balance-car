# DRV8701 模式 · Blue Pill 引脚引出图

**日期**：2026-12-02
**基于**：Blue Pill (STM32F103C8T6) 40 针标准排针，来源 pinoutdb DIP-40 编号 + solderhub 排针表（两源一致）
**视图方向**：USB 接口在上方、芯片面朝上。**请按你板子丝印核对左右列**（不同批次可能有差异）。

图例：★ = DRV8701 电机驱动脚（5 根，nSLEEP 已改由电机板开关控制）｜其他标注 = 已分配功能｜未标注 = 空闲/保留/电源

---

## 一、物理排针图（照着接线用）

```
                    USB 接口（上方）
                          ┌──┐
                          │  │
  左侧排针（从上到下）      └──┘      右侧排针（从上到下）
  ─────────────────────────────────────────────────────────
   PB12  nFAULT 预留          VBAT   备用电池（非 GPIO）
   PB13  nFAULT 预留          PC13   板载 LED
   PB14  悬空(TB6612用)       PC14   LSE 晶振
   PB15  悬空(不用)             PC15   LSE 晶振
   PA8   空闲                 PA0    ★EN_L 左电机 PWM
   PA9   HC05 TX              PA1    ★EN_R 右电机 PWM
   PA10  HC05 RX              PA2    VOFA TX
   PA11  USB D−               PA3    VOFA RX
   PA12  USB D+               PA4    ★PH_L 左方向
   PA15  JTAG 保留            PA5    ★PH_R 右方向
   PB3   JTAG 保留            PA6    左编码器 A
   PB4   JTAG 保留            PA7    左编码器 B
   PB5   悬空(TB6612用)       PB0    OLED SCL（软 I²C）
   PB6   右编码器 A           PB1    OLED SDA（软 I²C）
   PB7   右编码器 B           PB10   MPU6050 SCL（I²C2）
   PB8   心跳 LED             PB11   MPU6050 SDA（I²C2）
   PB9   状态 LED             NRST   复位
   5V    电源输入             3V3    3.3V
   GND   地                   GND    地
   3V3   3.3V                 GND    地
```

**SWD 调试口**（板子另一端 4 针）：`3V3 / PA13 (SWDIO) / PA14 (SWCLK) / GND`

---

## 二、DRV8701 六根驱动脚（接线重点）

| MCU 脚 | 物理位置 | 接 DRV8701 板 | 说明 |
|---|---|---|---|
| **PA0** | 右侧第 5 个 | EN_L（左电机 PWM） | TIM2_CH1，高电平有效 |
| **PA1** | 右侧第 6 个 | EN_R（右电机 PWM） | TIM2_CH2，高电平有效 |
| **PA4** | 右侧第 9 个 | PH_L（左方向） | 高=正转，低=反转 ← 实测确认 |
| **PA5** | 右侧第 10 个 | PH_R（右方向） | 同上 |
| PB15 | 左侧第 4 个 | **悬空不用** | nSLEEP 已改由电机板拨动开关独立控制，MCU 不接 |
| GND | 任一侧 | 驱动板 GND | 单点共地 |

**悬空脚**：PB5、PB14（原 TB6612 的 IN2L/IN2R），DRV8701 不用。

**电源**：VM ← 12V 电池（不经降压）；逻辑侧确认 3.3V 容忍。

---

## 三、其余功能脚速查

| 功能 | 引脚 | 外设 |
|---|---|---|
| 左编码器 A/B | PA6 / PA7 | TIM3_CH1/CH2 |
| 右编码器 A/B | PB6 / PB7 | TIM4_CH1/CH2 |
| MPU6050 | PB10 / PB11 | I²C2（硬件） |
| OLED | PB0 / PB1 | 软件 I²C |
| HC05 蓝牙 | PA9 / PA10 | USART1, 9600 |
| VOFA+ 调试 | PA2 / PA3 | USART2, 115200 |
| 心跳 / 状态 LED | PB8 / PB9 | GPIO |
| nFAULT（可选） | PB12 / PB13 | 预留，代码未用 |

---

## 四、5V 容忍提醒（接线别踩）

- **5V 容忍脚**：PA8~PA15、PB3/PB4、PB6~PB15
- **仅 3.3V**：PA0~PA7、PB0、PB1、PB5、PC13~PC15

DRV8701 用到的 PA0/PA1/PA4/PA5 都是 **3.3V only**——输出没问题（STM32 只出 3.3V），但**别把 5V 信号接到这些脚**。PB15 悬空不用。

---

## 五、接线后核对清单

- [ ] PA0/PA1 → EN_L/EN_R，万用表测不短路
- [ ] PA4/PA5 → PH_L/PH_R
- [ ] **PB15 悬空**（nSLEEP 由电机板开关控制，不接 MCU）
- [ ] 电机板 nSLEEP 开关：上电前拨到 **3.3V 侧（使能）**，拨 GND 侧为睡眠
- [ ] 共地连通
- [ ] PB5/PB14 悬空（若板上还焊着 TB6612 的线，拆掉）
- [ ] VM 12V 与 GND 不短路
- [ ] 板子丝印与上图左右列一致（不一致以实物为准，改表后接线）

完整切换步骤见 `DRV8701切换实施方案.md`。
