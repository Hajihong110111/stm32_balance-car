# 10 蓝牙与 Flash 保存

## 读前须知

本文说明手机命令怎样进入主循环，以及 PID 参数如何写入片内 Flash。需要了解串口接收、中断回调和“掉电后 RAM 会清空”的基本事实。

## 1. 一句话定位与生活比喻

HC-05 像无线对讲机：中断每次递来一个字节，收齐一行后放进待办队列，由主循环理解命令。Flash 像 MCU 内的记事本，保存的是 PID 参数，不是当前运行状态。

## 2. 涉及的 STM32 基础

USART1 接 HC-05，9600、8N1。UART 接收中断适合及时取走字节，但回调应短小；解析、格式化和较慢的输出放在主循环更合适。Flash 擦除以页为单位，STM32F103C8 的最后 1KB 页在本工程保留给参数。

## 3. 代码逐段讲解

`HC05_StartReceive()` 配置逐字节 `HAL_UART_Receive_IT()`；`HAL_UART_RxCpltCallback()` 仅在 USART1 上处理当前字节，遇到 CR/LF 时把非空行放入环形队列，然后重新挂接下一字节接收。过长行会丢弃到行尾并报告溢出；UART 错误回调清 ORE 后尝试恢复接收。

`HC05_ProcessCommands()` 每次最多取一行，在前台解析。单字母命令：`B/b` 启动（校准无效或 FALLEN 时拒绝）、`S/s` 停止、`P` 查询直立环增益、`I` 查询速度环增益、`W` 保存、`R` 恢复默认增益并请求保存。修改增益用 `1 kp ki kd`（直立环）或 `2 kp ki kd`（速度环）；数值需在 0..1000 且不能有多余字符。

Flash 结构包含 magic、六个浮点增益和 checksum。保存前拒绝 BALANCING 状态，解锁 Flash、保存并验证参数；擦除/编程期间保存原 PRIMASK、关闭中断，完成后恢复原中断状态。程序先写其他数据，再写 magic 字作为有效记录标记。`FlashStore_Init()` 仅当 magic、校验和范围都合法时恢复增益。链接脚本把代码 FLASH 限在 63KB，并单独保留最后 1KB。

## 4. 调试与验证

先在车轮架空且电机断开的安全状态下，通过手机查询 `P`/`I`，修改增益后再查询确认；`W` 保存后正常断电重启，再查询是否仍在。这个验证只证明一次完整保存后的掉电保持；不代表断电恰好发生在擦除/编程中也能恢复旧值。遇到 `ERR stop balance before saving`，先发 `S` 停止再保存。

## 5. 常见坑 / 踩坑现场

- 不要在 UART ISR 里执行 Flash 擦写、复杂字符串解析或长时间发送；当前回调只收集字节，Flash 请求由主循环处理。
- Flash 页与程序镜像必须不重叠；链接脚本的 ASSERT 是关键保护，不要随意改回整个 64KB 都给代码。
- `W` 和 `R` 请求不是“已保存”的证明；只有主循环收到 Flash 返回成功并复核记录后才回成功字符串。
- HC-05 的发送函数仍使用阻塞式 USART1 发送，超时 100ms；它可能拖延前台调度，不能把“接收是中断”误认为整个蓝牙模块完全非阻塞。

### 源码索引

- [hc05.h：命令结果和接口](../../projects/balance_f103_model_D1/BSP/hc05.h#L1-L14)
- [hc05.c：接收队列和 UART 回调](../../projects/balance_f103_model_D1/BSP/hc05.c#L1-L129)
- [hc05.c：命令解析与错误恢复](../../projects/balance_f103_model_D1/BSP/hc05.c#L130-L296)
- [flash_store.h：保存数据结构](../../projects/balance_f103_model_D1/BSP/flash_store.h#L1-L25)
- [flash_store.c：校验、加载和写入](../../projects/balance_f103_model_D1/BSP/flash_store.c#L1-L124)
- [STM32F103xx_FLASH.ld：63KB 程序区与 1KB 保留页](../../projects/balance_f103_model_D1/STM32F103xx_FLASH.ld#L52-L63)
- [main.c：主循环处理命令与保存请求](../../projects/balance_f103_model_D1/Core/Src/main.c#L227-L251)
