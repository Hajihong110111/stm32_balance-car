# 01 main 与调度器

## 读前须知

本文讲程序从复位后怎样走到循环任务。需要知道 C 函数调用、`if` 和结构体；HAL 生成的初始化函数只作整体说明，不逐行拆解 CubeMX 代码。

## 1. 一句话定位与生活比喻

`main.c` 是车间的值班台：先把电源、外设和模块准备好，再按钟表检查“谁到时间了”。调度器像几个闹钟共用一个值班员，不是每个任务各占一只硬件定时器。

## 2. 涉及的 STM32 基础

- **GPIO** 是可配置输入/输出的引脚；推挽输出主动拉高或拉低，适合 LED、方向脚。PB8 心跳灯每 500ms 翻转一次，所以完整亮灭周期约 1 秒。
- **SysTick 与 `HAL_GetTick()`**：HAL 维护的毫秒计数器由 `SysTick_Handler()` 中的 `HAL_IncTick()` 递增。读取 tick 不会等待；以 `now - last >= period` 计算时间差，即使 32 位计数器回绕也能工作（前提是轮询间隔远小于回绕周期）。
- **NVIC** 是 Cortex-M 的中断管理器，优先级决定多个中断同时到来时谁先执行、谁可以抢占谁；它不决定普通主循环任务的先后。此处 `Scheduler_Run()` 是主循环轮询，不是 TIM 更新中断；USART1 接收才使用 HAL 中断回调。

## 3. 代码逐段讲解

`main()` 的骨架是 `HAL_Init()` → `SystemClock_Config()` → `MX_*_Init()` → 用户模块初始化 → `while (1)`。本工程配置 HSE 经 PLL ×9 得到 72MHz；然后依次初始化 GPIO、I²C2、TIM2/3/4 与 USART1/2。实际初始化细节属于 CubeMX 生成代码，阅读时以 USER CODE 区和调用顺序为主。

`ScheduledTask` 保存周期、上次运行 tick 和无参数回调。`Scheduler_Register()` 拒绝周期为 0、空回调或超过 `SCHED_MAX_TASKS` 的注册；成功时将起始时刻设为当前 tick。`Scheduler_Run(now)` 遍历任务，满足 `(uint32_t)(now - last_tick) >= period_ms` 时先更新时间戳，再调用回调。先更新时间戳可避免回调耗时导致同一轮重复触发。

启动段先初始化协议、系统模式（OLED/MPU）、遥测和编码器，再启动电机接口；非校准模式下初始化平衡控制器、读取 Flash 参数、挂起 HC-05 单字节接收，并把 `Balance_Task` 注册为 5ms 任务。循环里先处理蓝牙命令/保存请求，再调用 `Scheduler_Run(HAL_GetTick())`。`__io_putchar()` 让 `printf()` 的单字节输出走 USART2，超时为 10ms；错误处理函数关闭中断后停在死循环，便于调试器停留定位。

`Mode_Task()` 在普通模式下调用 `Mode1_Task()`：仪表盘由遥测缓存更新；该任务还约每秒读取 MPU 并更新旧状态字符串，每两秒用 HC-05 回传六轴文本。当前 `OLED_DASHBOARD_MODE=1`，默认显示仪表盘，不调用旧的三页轮播 `OLED_Task()`。初始化时 `SystemMode_Init()` 先点亮 OLED、显示校准提示，等待 200ms 后才探测并校准 MPU6050。这样能把“外设准备”和“周期运行”分开看。

`stm32f1xx_it.c` 的 USER CODE 区目前没有额外业务 ISR。`SysTick_Handler()` 递增 HAL tick；`USART1_IRQHandler()` 把接收中断交给 `HAL_UART_IRQHandler()`，再由 HC-05 回调处理字节。NVIC 的优先级/外设 GPIO 配置由 MSP 文件生成，不要把空的 USER CODE 区误读成“没有中断”。

## 4. 调试与验证

1. 断点依次放在 `main()` 初始化段、`Scheduler_Register()` 和 `Scheduler_Run()`，确认注册数量与回调触发。
2. 用逻辑分析仪或串口助手确认 USART2 为 115200、收到 `hello`；用 LED 或示波器确认 PB8 每约 500ms 翻转。
3. 看 5ms 任务时记录相邻 tick 差值；若有明显大于 5ms 的间隔，检查 OLED/蓝牙/串口等阻塞调用，不要只看宏定义就断言实时周期准确。

## 5. 常见坑 / 踩坑现场

- `HAL_Delay()` 会让当前执行路径等待；放进频繁任务会拖慢其他任务。本工程的校准/上电等待只在初始化阶段。
- `last = now` 是“从本次实际执行时刻重新计时”，可能累积调度漂移；这里优先避免补跑风暴，不能据此保证准点。
- `printf()` 和协议遥测共用 USART2，都是前台阻塞发送；不要从多个并发上下文抢同一 UART。

### 源码索引

- [main.c：调度器与任务](../../projects/balance_f103_model_D1/Core/Src/main.c#L26-L153)
- [main.c：启动顺序与循环](../../projects/balance_f103_model_D1/Core/Src/main.c#L155-L265)
- [system_mode.c：上电初始化和模式任务](../../projects/balance_f103_model_D1/BSP/system_mode.c#L13-L107)
- [stm32f1xx_it.c：SysTick/USART1 IRQ](../../projects/balance_f103_model_D1/Core/Src/stm32f1xx_it.c#L125-L174)
- [main.h：应用 GPIO 引脚宏](../../projects/balance_f103_model_D1/Core/Inc/main.h#L58-L78)
- [config.h：任务周期和容量](../../projects/balance_f103_model_D1/Config/config.h#L1-L19)
