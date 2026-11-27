# 桌面环境监测站（STM32F103ZET6）

基于正点原子 STM32F103ZET6 精英板的桌面温湿度监测站：DHT11 采集 → 0.96" OLED 显示 → 串口上传 → 超阈值报警。
**全部驱动直接操作寄存器实现，不依赖标准外设库/HAL**，只有一个 `main.c`。

> 开发环境：Keil MDK 5，SYSCLK 72MHz，宏 `STM32F10X_HD`，勾选 Use MicroLIB
> 状态：硬件与四项功能全部在实物上验证通过（2026-11）

![实物接线](images/board.jpg)

![OLED 显示](images/oled.jpg)

---

## 1. 功能

| 功能 | 实现 |
|---|---|
| 温湿度采集 | DHT11 单总线，PA1，40 位数据 + 校验和 |
| 本地显示 | 0.96" SSD1306 OLED（128x64），软件 I2C，PB6=SCL / PB7=SDA |
| 数据上传 | USART1 115200 8N1，每 2 秒一行 `T=25,H=32,OK` |
| 阈值报警 | 超上限/低于下限时 OLED 显示 `ALARM`，DS0 从 1s 慢闪变 200ms 快闪 |
| 页面切换 | KEY0（PE4）在「实时值」与「历史极值」两页之间切换 |
| 自检 | 启动时打印数据线电平与当前阈值，改参数后不用猜板子里是哪一版 |

### 两个界面

```
实时值页                     历史极值页
┌────────────────────┐      ┌────────────────────┐
│ ENV STATION        │      │ HISTORY            │
│ TEMP        HUMI   │      │ T MAX 25           │
│  25C         32%   │      │ T MIN 24           │
│                    │      │ H MAX 34           │
│ ALARM / OK         │      │ H MIN 31  LIM T30  │
└────────────────────┘      └────────────────────┘
```

### 串口输出

```
===== ENV STATION READY =====
PA1 idle=1 (expect 1)
TH: T>30 T<5 H>70
T=temp,H=humi,state
T=25,H=32,OK
T=25,H=32,OK
T=25,H=31,ALARM
```

每行都是定长字段，串口助手「保存接收数据」后可以直接当 CSV 导入 Excel 画曲线。

---

## 2. 硬件

| 器件 | 型号 | 备注 |
|---|---|---|
| 主控板 | 正点原子 STM32F103ZET6 精英板 | LQFP144，大容量 HD |
| 传感器 | DHT11 模块（3 针蓝板） | 自带 10k 上拉 |
| 显示屏 | 0.96" SSD1306 OLED | I2C，4 针 |
| 下载/串口 | 板载 CH340（USB_232 口） | 一根 USB 线搞定供电 + 串口 |

### 接线

| 器件 | 引脚 | 接到 | 说明 |
|---|---|---|---|
| DHT11 | VCC | **3.3V** | 不要接 5V，PA1 不是 5V 容忍脚 |
| DHT11 | GND | GND | |
| DHT11 | DATA | **PA1** | 自带 10k 上拉，不用外接电阻 |
| OLED | VCC | 3.3V | 接反会烧，插之前看丝印 |
| OLED | GND | GND | |
| OLED | SCL | **PB6** | 软件 I2C |
| OLED | SDA | **PB7** | 软件 I2C |
| 板载 | DS0 | PB5 | 低电平亮，无需接线 |
| 板载 | KEY0 | PE4 | 按下为低，无需接线 |
| 板载 | USART1 | PA9 / PA10 | 走 USB_232 口，无需接线 |

---

## 3. 编译与下载

1. 用任意 STM32F103 **大容量（HD）** 工程模板（keil 工程需含 `startup_stm32f10x_hd.s`、`system_stm32f10x.c`、`core_cm3.c`）
2. 把 `main.c` 的内容整个替换进工程的 `main.c`
3. `Options for Target` → `Target` 页 → 勾选 **Use MicroLIB**（不勾 `printf` 一个字都不出）
4. `Options for Target` → `C/C++` 页 → `Define` 里有 `STM32F10X_HD`
5. 编译 → 下载 → 复位

串口助手：115200 / 8 数据位 / 1 停止位 / 无校验 / 无流控 / 文本模式。

---

## 4. 上电验证顺序

按顺序验，前一步不通就不用看后面，能省很多时间。

| 步骤 | 应该看到 | 看不到说明 |
|---|---|---|
| ① 串口 | `ENV STATION READY` + `PA1 idle=1` | 串口/时钟/printf 问题，与传感器无关 |
| ② 串口 | `T=xx,H=yy,OK` | DHT11 没读通（见故障表） |
| ③ OLED | 大字温湿度 | I2C 接线或地址问题 |
| ④ 报警 | 临时把 `TH_TEMP_HI` 改到比室温低，出现 `ALARM` + 快闪 | 阈值判断问题 |
| ⑤ 按键 | 按 KEY0 翻到 `HISTORY` 页 | 按键消抖或引脚问题 |

> ④ 只改一个宏就能验证：把 `TH_TEMP_HI` 从 30 改成 20，室温 25 立刻报警，验完改回 30。

---

## 5. 代码结构与关键实现

| 代码段 | 作用 | 涉及寄存器（RM0008 章节） |
|---|---|---|
| `delay_us / delay_ms` | 微秒级精确延时 | SysTick：CTRL / VAL / LOAD（Cortex-M3 权威指南） |
| `UART1_Init` | 串口 115200 | `RCC->APB2ENR`(6.3.7)、`GPIOA->CRH`(8.2.2)、`USART1->BRR/CR1` |
| `fputc` | printf 重定向 | `USART1->SR` 的 TXE = bit7 |
| `DHT11_Read` | 单总线读 40 位 | `GPIOA->CRL`(8.2.1)、`IDR`(8.2.3)、`ODR`(8.2.4)、`BSRR`(8.2.5)、`BRR`(8.2.6) |
| `i2c_* / OLED_*` | 软件 I2C + SSD1306 | 同上 GPIO 寄存器 |
| `app_draw` | 两页界面排版 | 先在 `oled_buf[8][128]` 画点，再 `OLED_Refresh` 整屏刷 |
| `idle_10ms` | 心跳灯 / 报警闪烁 / 按键扫描 | `GPIOE->IDR`、`GPIOB->ODR ^=` |

### 为什么必须用 SysTick 做微秒延时

DHT11 把数据编在**电平持续时间**里：每一位都是「低 50us + 高 26us（0）/ 70us（1）」。差 20us 就会把 0 读成 1。
空循环延时在不同编译器优化、不同温度下都会漂，所以延时换成 SysTick 硬件计数：

```c
static void delay_us(uint32_t us)          /* 72MHz：1us = 72 个计数 */
{
    SysTick->LOAD = us * 72u - 1u;
    SysTick->VAL  = 0u;
    SysTick->CTRL = 5u;                    /* 使能 + 时钟源 HCLK，不中断 */
    while (!(SysTick->CTRL & (1u << 16))); /* 等 COUNTFLAG 置位 */
    SysTick->CTRL = 0u;
}
```

---

## 6. 踩过的坑（调试记录）

这三个都是真实踩到并定位的，也正好覆盖了嵌入式调试最常见的三类问题：

1. **`RCC->APB2ENR` 位写反，灯不亮但程序不报错。**
   把 `IOPBEN`（bit3）、`IOPEEN`（bit6）写成了 bit2/bit5，时钟没开 → 后面所有 GPIO 寄存器写入无效。
   教训：**值没变 = 时钟没开或写错寄存器；值变了功能不对 = 配置（模式位/极性）**。

2. **串口全是乱码，查了半天以为是编码问题。**
   实际是 `USART1->BRR` 按 HSI 8MHz 算成了 `0x457`，而 `SystemInit` 早已把 PLL 配到 72MHz，正确值是 `0x271`（72000000 / 115200 = 625）。
   教训：**一次只改一个变量**，否则修好了也不知道是哪个改动起的作用。

3. **DHT11 每次都返回校验错误。**
   释放总线后我先去等「高电平」，但模块最快 20us 就会拉低开始应答，这一步把应答信号整个等过去了，40 位数据整体错一位，校验和永远对不上。
   正确的应答检测是：拉低 ≥18ms → 切输入 → **先等低**（应答低 80us）→ 等高（80us）→ 等低 → 再读 40 位。
   教训：**每次都在同一处失败 = 时序问题；偶发失败才是接触不良**。

---

## 7. 可调参数

```c
#define TH_TEMP_HI   30     /* 温度报警上限（℃） */
#define TH_TEMP_LO    5     /* 温度报警下限 */
#define TH_HUMI_HI   70     /* 湿度报警上限（%） */
#define SAMPLE_MS  2000     /* 采样周期，DHT11 两次读取必须 ≥1000ms */
```

第二页的 `LIM T30 H70` 跟随上面的宏自动变化，不用手动同步。

---

## 8. 已知限制

- DHT11 精度只有 ±2℃ / ±5%RH，且两次读取间隔必须 ≥1s，不适合快速变化的场景
- 主循环用「采样 → 睡 2 秒」的方式，采样间隔内不能做别的事（后续改定时器中断）
- 阈值写死在代码里，改一次要重新烧录（后续加串口命令）
- 没有外壳，长期放桌上注意防尘

---

## 9. 后续计划

- [ ] 用 TIM2 1ms 中断做采样节拍，主循环改成状态机（不再 `delay_ms` 等待）
- [ ] 串口接收命令在线改阈值，例如 `SET T 28`
- [ ] 串口数据存 CSV，画 24 小时曲线
- [ ] 接蜂鸣器做声音报警（引脚以精英板原理图为准）
- [ ] 迁移到 FreeRTOS 版本（下一步学习计划）

---

## 10. 目录

```
EnvStation/
├── main.c          # 全部代码：延时 / 串口 / DHT11 / OLED / 界面 / 报警
├── README.md
├── .gitignore      # 挡掉 Keil 的 Objects/、Listings/ 等编译产物
└── images/
    ├── board.jpg   # 实物接线照片
    └── oled.jpg    # 屏幕特写
```

## 参考

- RM0008《STM32F10xxx 参考手册》，RCC 第 6 章、GPIO 第 8 章、USART 第 27 章
- DS5792《STM32F103xE 数据手册》
- 《Cortex-M3 权威指南》——SysTick、NVIC
- DHT11 数据手册（Aosong）
- SSD1306 数据手册（ Solomon Systech ）
