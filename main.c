#include "stm32f10x.h"
#include <stdio.h>

/* ==========================================================================
   桌面环境监测站  ——  单文件完整版
   板子：正点原子 STM32F103ZET6 精英板（宏 STM32F10X_HD，SYSCLK 72MHz）
   功能：DHT11 读温湿度 -> OLED 显示 -> 串口上传 -> 超阈值报警（DS0 快闪）
   接线：
     DHT11   VCC->3.3V   GND->GND   DATA->PA1
     OLED    VCC->3.3V   GND->GND   SCL->PB6   SDA->PB7
     板载    DS0=PB5(低电平亮)   KEY0=PE4(按下为低)   USART1=PA9/PA10->CH340
   注意：Keil 里必须勾 Use MicroLIB，否则 printf 不出字。
   ========================================================================== */

/* ---------------------------- 可修改的参数 ---------------------------- */
#define TH_TEMP_HI      30          /* 温度上限，超过就报警（摄氏度） */
#define TH_TEMP_LO       5          /* 温度下限，低于就报警 */
#define TH_HUMI_HI      70          /* 湿度上限，超过就报警（%） */
#define SAMPLE_MS     2000          /* 采样周期，DHT11 两次读之间必须 >=1s */

/* ---------------------------- 引脚定义 ---------------------------- */
#define LED_PORT      GPIOB
#define LED_PIN        5            /* DS0，低电平点亮 */

#define KEY_PORT      GPIOE
#define KEY_PIN        4            /* KEY0，按下为低电平 */

#define DHT_PORT      GPIOA
#define DHT_PIN        1            /* DHT11 数据脚 */
#define DHT_BIT       (1u << DHT_PIN)

#define SCL_PIN        6            /* OLED SCL -> PB6 */
#define SDA_PIN        7            /* OLED SDA -> PB7 */
#define OLED_ADDR   0x78            /* 全黑就改成 0x7A */

#define SCL_H()  (GPIOB->BSRR = (1u << SCL_PIN))
#define SCL_L()  (GPIOB->BSRR = (1u << (SCL_PIN + 16)))
#define SDA_H()  (GPIOB->BSRR = (1u << SDA_PIN))
#define SDA_L()  (GPIOB->BSRR = (1u << (SDA_PIN + 16)))


/* ======================= 1. SysTick 微秒级延时 =======================
   SysTick 是内核里的 24 位递减计数器，不需要开时钟。
   CTRL: bit16 COUNTFLAG(减到 0 置 1)  bit2 CLKSOURCE(1=HCLK)  bit0 ENABLE
   72MHz 下 1us = 72 个计数
   ==================================================================== */
#define SYSCLK_MHZ  72u

static void delay_us(uint32_t us)
{
    if (us == 0u) return;
    if (us > 233000u) us = 233000u;          /* LOAD 24 位上限，72*233000 < 2^24 */

    SysTick->LOAD = us * SYSCLK_MHZ - 1u;
    SysTick->VAL  = 0u;
    SysTick->CTRL = 5u;                       /* bit2=1 用 HCLK，bit0=1 启动 */
    while ((SysTick->CTRL & (1u << 16)) == 0u) { }   /* 等 COUNTFLAG */
    SysTick->CTRL = 0u;
    SysTick->VAL  = 0u;
}

static void delay_ms(uint32_t ms)
{
    while (ms--) delay_us(1000u);
}


/* ======================= 2. USART1 + printf =======================
   SR 状态寄存器：bit7 TXE(发送寄存器空)  bit5 RXNE(收到一个字节)
   BRR 波特率寄存器：整数在 bit15:4，1/16 小数在 bit3:0
   72MHz/115200 = 625 = 0x271
   ================================================================= */
static void UART1_Init(uint32_t baud)
{
    RCC->APB2ENR |= (1u << 2) | (1u << 14);   /* GPIOA + USART1 时钟 */

    GPIOA->CRH &= ~(0xFu << 4);               /* PA9 = TX：复用推挽 0xB */
    GPIOA->CRH |=  (0xBu << 4);
    GPIOA->CRH &= ~(0xFu << 8);               /* PA10 = RX：上拉输入 0x8 */
    GPIOA->CRH |=  (0x8u << 8);
    GPIOA->ODR |=  (1u << 10);

    USART1->BRR = (uint16_t)((72000000u + baud / 2u) / baud);
    USART1->CR1 |= (1u << 13) | (1u << 3) | (1u << 2);   /* UE | TE | RE */
}

/* printf 重定向：C 库输出每个字符都会调这个函数 */
int fputc(int ch, FILE *f)
{
    (void)f;
    while ((USART1->SR & (1u << 7)) == 0u) { }   /* 等 TXE=1 */
    USART1->DR = (uint8_t)ch;
    return ch;
}


/* ======================= 3. DHT11 单总线驱动 =======================
   DHT11 用"高低电平持续时间"编码数据：
     主机拉低 >=18ms  ->  释放 20~40us
     模块应答：低 80us + 高 80us
     之后 40 位数据（湿度整数/湿度小数/温度整数/温度小数/校验和），
     每一位 = 低 50us + 高 26us(表示0) 或 高 70us(表示1)
   所以必须能 1us 级地"等电平变化"，这就是上面 SysTick 延时的用途。
   ================================================================= */
static void DHT11_Init(void)
{
    RCC->APB2ENR |= (1u << 2);                          /* GPIOA 时钟 */
    DHT_PORT->CRL &= ~(0xFu << (DHT_PIN * 4));
    DHT_PORT->CRL |=  (0x8u << (DHT_PIN * 4));          /* 上拉输入 */
    DHT_PORT->ODR |=  DHT_BIT;                          /* ODR=1 选上拉 */
}

static void dht_out(void)                               /* 切成推挽输出 2MHz */
{
    DHT_PORT->CRL &= ~(0xFu << (DHT_PIN * 4));
    DHT_PORT->CRL |=  (0x2u << (DHT_PIN * 4));
}

static void dht_in(void)                                /* 切回上拉输入 */
{
    DHT_PORT->CRL &= ~(0xFu << (DHT_PIN * 4));
    DHT_PORT->CRL |=  (0x8u << (DHT_PIN * 4));
    DHT_PORT->ODR |=  DHT_BIT;
}

/* 等引脚变成 lv 这个电平，最多等 us_max 微秒；超时返回 1 */
static uint8_t dht_wait(uint8_t lv, uint16_t us_max)
{
    while (((DHT_PORT->IDR >> DHT_PIN) & 1u) != lv)
    {
        if (us_max-- == 0u) return 1u;
        delay_us(1u);
    }
    return 0u;
}

/* 读一次温湿度：成功返回 1，失败返回 0 */
static uint8_t DHT11_Read(uint8_t *t, uint8_t *h)
{
    uint8_t d[5] = {0, 0, 0, 0, 0};
    uint8_t i, j, sum;

    /* --- 起始信号 --- */
    DHT_PORT->BRR = DHT_BIT;        /* 先把输出数据设成 0，切输出时直接就是低 */
    dht_out();
    delay_ms(20);                   /* 拉低 >=18ms */
    dht_in();                       /* 切成输入 = 释放总线，交给上拉和模块 */

    /* --- 等模块应答：拉低 80us -> 拉高 80us ---
       坑：不能假设"释放后线一定是高的"。模块最快 20us 就会拉低，
       那时如果先去等"高电平"，就会把这一位吃掉，后面 40 位整体错一位，
       校验和永远对不上 —— 表现就是每次都 ERR。 */
    if (dht_wait(0, 200u)) return 0u;   /* 等应答低电平开始 */
    if (dht_wait(1, 200u)) return 0u;   /* 应答低 80us 结束 */
    if (dht_wait(0, 200u)) return 0u;   /* 应答高 80us 结束，进入第 1 位 */

    /* --- 读 40 位 --- */
    for (i = 0; i < 5u; i++)
    {
        for (j = 0; j < 8u; j++)
        {
            if (dht_wait(1, 100u)) return 0u;   /* 50us 低电平结束，上升沿 */
            delay_us(40);                        /* 40us 后还高 = 1，已低 = 0 */
            d[i] <<= 1;
            if ((DHT_PORT->IDR & DHT_BIT) != 0u) d[i] |= 1u;
            if (dht_wait(0, 100u)) return 0u;    /* 等这一位的高电平结束 */
        }
    }

    /* --- 校验：前 4 字节之和的低 8 位 == 第 5 字节 --- */
    sum = (uint8_t)(d[0] + d[1] + d[2] + d[3]);
    if (sum != d[4]) return 0u;

    *h = d[0];      /* 湿度整数部分 */
    *t = d[2];      /* 温度整数部分 */
    return 1u;
}


/* ======================= 4. 软件 I2C + SSD1306 OLED ======================= */
static void i2c_delay(void)
{
    volatile unsigned int i = 12;   /* 花屏就把 12 改成 20 */
    while (i--) { __NOP(); }
}

static void i2c_start(void)
{
    SDA_H(); SCL_H(); i2c_delay();
    SDA_L(); i2c_delay();
    SCL_L(); i2c_delay();
}

static void i2c_stop(void)
{
    SCL_L(); SDA_L(); i2c_delay();
    SCL_H(); i2c_delay();
    SDA_H(); i2c_delay();
}

static void i2c_write(uint8_t b)
{
    uint8_t i;
    for (i = 0; i < 8u; i++)
    {
        if (b & 0x80u) SDA_H(); else SDA_L();
        i2c_delay();
        SCL_H(); i2c_delay();
        SCL_L(); i2c_delay();
        b <<= 1;
    }
    SDA_H(); i2c_delay();           /* 第 9 个时钟：读应答，这里不检查 */
    SCL_H(); i2c_delay();
    SCL_L(); i2c_delay();
}

static void oled_cmd(uint8_t c)
{
    i2c_start();
    i2c_write(OLED_ADDR);
    i2c_write(0x00);                /* 0x00 = 后面是命令 */
    i2c_write(c);
    i2c_stop();
}

static void oled_cmd2(uint8_t c, uint8_t d) { oled_cmd(c); oled_cmd(d); }

static void OLED_Init(void)
{
    RCC->APB2ENR |= (1u << 3);                        /* GPIOB 时钟 */
    GPIOB->CRL &= ~(0xFFu << 24);                     /* PB6/PB7 推挽输出 */
    GPIOB->CRL |=  (0x22u << 24);
    SCL_H(); SDA_H();

    oled_cmd(0xAE);          /* 关显示 */
    oled_cmd2(0xD5, 0x80);   /* 时钟分频 */
    oled_cmd2(0xA8, 0x3F);   /* 1/64 占空比 */
    oled_cmd2(0xD3, 0x00);   /* 显示偏移 0 */
    oled_cmd(0x40);          /* 起始行 0 */
    oled_cmd2(0x8D, 0x14);   /* 开电荷泵，不开就全黑 */
    oled_cmd2(0x20, 0x00);   /* 水平寻址模式 */
    oled_cmd(0xA1);          /* 左右方向 */
    oled_cmd(0xC8);          /* 上下方向 */
    oled_cmd2(0xDA, 0x12);   /* COM 引脚配置 */
    oled_cmd2(0x81, 0xCF);   /* 对比度 */
    oled_cmd2(0xD9, 0xF1);   /* 预充电周期 */
    oled_cmd2(0xDB, 0x40);   /* VCOMH */
    oled_cmd(0xA4);          /* 按显存显示 */
    oled_cmd(0xA6);          /* 正常（非反色） */
    oled_cmd(0x2E);          /* 关滚动 */
    oled_cmd(0xAF);          /* 开显示 */
}

static uint8_t oled_buf[8][128];   /* 显存：8 页 x 128 列，1 位 = 1 个像素 */

static void OLED_Clear(void)
{
    uint8_t p, i;
    for (p = 0; p < 8u; p++)
        for (i = 0; i < 128u; i++)
            oled_buf[p][i] = 0u;
}

static void px(int16_t x, int16_t y)
{
    if (x < 0 || x > 127 || y < 0 || y > 63) return;
    oled_buf[y >> 3][x] |= (uint8_t)(1u << (y & 7));
}

static void OLED_Refresh(void)
{
    uint8_t p, i;
    for (p = 0; p < 8u; p++)
    {
        oled_cmd((uint8_t)(0xB0u | p));   /* 页地址 */
        oled_cmd(0x00);                   /* 列地址低 4 位 */
        oled_cmd(0x10);                   /* 列地址高 4 位 */
        i2c_start();
        i2c_write(OLED_ADDR);
        i2c_write(0x40);                  /* 0x40 = 后面是显存数据 */
        for (i = 0; i < 128u; i++) i2c_write(oled_buf[p][i]);
        i2c_stop();
    }
}

/* 5x7 点阵字库：0=' ' 1-26=A-Z 27-36=0-9 37=':' 38='.' 39='-' 40='%' */
static const uint8_t font5x7[41][7] =
{
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00},   /* ' ' */
    {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11},   /* 'A' */
    {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E},   /* 'B' */
    {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E},   /* 'C' */
    {0x1E,0x11,0x11,0x11,0x11,0x11,0x1E},   /* 'D' */
    {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F},   /* 'E' */
    {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10},   /* 'F' */
    {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F},   /* 'G' */
    {0x11,0x11,0x11,0x1F,0x11,0x11,0x11},   /* 'H' */
    {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E},   /* 'I' */
    {0x07,0x02,0x02,0x02,0x02,0x12,0x0C},   /* 'J' */
    {0x11,0x12,0x14,0x18,0x14,0x12,0x11},   /* 'K' */
    {0x10,0x10,0x10,0x10,0x10,0x10,0x1F},   /* 'L' */
    {0x11,0x1B,0x15,0x15,0x11,0x11,0x11},   /* 'M' */
    {0x11,0x19,0x15,0x13,0x11,0x11,0x11},   /* 'N' */
    {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E},   /* 'O' */
    {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10},   /* 'P' */
    {0x0E,0x11,0x11,0x11,0x15,0x13,0x0F},   /* 'Q' */
    {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11},   /* 'R' */
    {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E},   /* 'S' */
    {0x1F,0x04,0x04,0x04,0x04,0x04,0x04},   /* 'T' */
    {0x11,0x11,0x11,0x11,0x11,0x11,0x0E},   /* 'U' */
    {0x11,0x11,0x11,0x11,0x11,0x0A,0x04},   /* 'V' */
    {0x11,0x11,0x11,0x15,0x15,0x1B,0x11},   /* 'W' */
    {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11},   /* 'X' */
    {0x11,0x11,0x0A,0x04,0x04,0x04,0x04},   /* 'Y' */
    {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F},   /* 'Z' */
    {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E},   /* '0' */
    {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E},   /* '1' */
    {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F},   /* '2' */
    {0x1F,0x02,0x04,0x02,0x01,0x11,0x0E},   /* '3' */
    {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02},   /* '4' */
    {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E},   /* '5' */
    {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E},   /* '6' */
    {0x1F,0x01,0x02,0x04,0x08,0x08,0x08},   /* '7' */
    {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E},   /* '8' */
    {0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C},   /* '9' */
    {0x00,0x0C,0x0C,0x00,0x0C,0x0C,0x00},   /* ':' */
    {0x00,0x00,0x00,0x00,0x00,0x0C,0x0C},   /* '.' */
    {0x00,0x00,0x00,0x1F,0x00,0x00,0x00},   /* '-' */
    {0x18,0x19,0x02,0x04,0x08,0x13,0x03},   /* '%' */
};

static uint8_t glyph_index(char c)
{
    if (c >= 'a' && c <= 'z') c = (char)(c - 32);    /* 小写自动转大写 */
    if (c >= 'A' && c <= 'Z') return (uint8_t)(c - 'A' + 1);
    if (c >= '0' && c <= '9') return (uint8_t)(c - '0' + 27);
    if (c == ':') return 37;
    if (c == '.') return 38;
    if (c == '-') return 39;
    if (c == '%') return 40;
    return 0;
}

/* 画一个字符，s 是放大倍数（1=6x8，3=18x21） */
static void chr(uint8_t x, uint8_t y, char c, uint8_t s)
{
    uint8_t idx = glyph_index(c), r, col, dy, dx;
    for (r = 0; r < 7u; r++)
        for (col = 0; col < 5u; col++)
            if (font5x7[idx][r] & (uint8_t)(1u << (4 - col)))
                for (dy = 0; dy < s; dy++)
                    for (dx = 0; dx < s; dx++)
                        px((int16_t)(x + col * s + dx), (int16_t)(y + r * s + dy));
}

static void OLED_ShowString(uint8_t x, uint8_t y, const char *p, uint8_t s)
{
    while (*p) { chr(x, y, *p, s); x = (uint8_t)(x + 6 * s); p++; }
}

static void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t v, uint8_t s)
{
    char b[10];
    uint8_t n = 0, i;
    if (v == 0u) { chr(x, y, '0', s); return; }
    while (v) { b[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    for (i = 0; i < n; i++) chr((uint8_t)(x + i * 6 * s), y, b[n - 1 - i], s);
}

/* 固定两位，不足补 0：5 -> "05" */
static void OLED_ShowNum2(uint8_t x, uint8_t y, uint32_t v, uint8_t s)
{
    chr(x, y, (char)('0' + (v / 10u) % 10u), s);
    chr((uint8_t)(x + 6 * s), y, (char)('0' + v % 10u), s);
}


/* ======================= 5. 应用层 ======================= */
static uint8_t  g_t = 0, g_h = 0;              /* 当前温湿度 */
static uint8_t  g_ok = 0;                      /* 本次读成功？ */
static uint8_t  g_tmax = 0, g_tmin = 99;
static uint8_t  g_hmax = 0, g_hmin = 99;
static uint32_t g_err = 0;                     /* 读失败次数 */
static uint32_t g_tick10 = 0;                  /* 10ms 计数 */
static uint32_t g_lastkey = 0;
static uint8_t  g_page = 0;                    /* 0=主界面 1=极值界面 */

static uint8_t alarm_on(void)
{
    if (!g_ok) return 0u;
    if (g_t > TH_TEMP_HI || g_t < TH_TEMP_LO) return 1u;
    if (g_h > TH_HUMI_HI) return 1u;
    return 0u;
}

static void app_draw(void)
{
    OLED_Clear();

    if (g_page == 0u)
    {
        OLED_ShowString(0, 0, "ENV STATION", 1);

        OLED_ShowString(0, 10, "TEMP", 1);
        OLED_ShowNum2(0, 20, g_t, 3);          /* 大号两位数字 */
        OLED_ShowString(40, 34, "C", 1);

        OLED_ShowString(70, 10, "HUMI", 1);
        OLED_ShowNum2(66, 20, g_h, 3);
        OLED_ShowString(104, 34, "%", 1);

        if (!g_ok)                OLED_ShowString(0, 54, "NO SENSOR", 1);
        else if (alarm_on())      OLED_ShowString(0, 54, "ALARM", 1);
        else                      OLED_ShowString(0, 54, "OK", 1);
    }
    else
    {
        OLED_ShowString(0, 0, "HISTORY", 1);

        OLED_ShowString(0, 12, "T MAX", 1);  OLED_ShowNum2(48, 12, g_tmax, 1);
        OLED_ShowString(0, 22, "T MIN", 1);  OLED_ShowNum2(48, 22, g_tmin, 1);
        OLED_ShowString(0, 32, "H MAX", 1);  OLED_ShowNum2(48, 32, g_hmax, 1);
        OLED_ShowString(0, 42, "H MIN", 1);  OLED_ShowNum2(48, 42, g_hmin, 1);
        /* 阈值跟着宏走，改上面的 TH_xxx 这里自动变，不会显示对不上 */
        OLED_ShowString(0, 54, "LIM", 1);
        OLED_ShowString(18, 54, "T", 1);   OLED_ShowNum2(26, 54, (uint32_t)TH_TEMP_HI, 1);
        OLED_ShowString(40, 54, "H", 1);   OLED_ShowNum2(48, 54, (uint32_t)TH_HUMI_HI, 1);
    }

    OLED_Refresh();
}

/* 每 10ms 调一次：心跳灯 + 报警闪烁 + 按键扫描 */
static void idle_10ms(void)
{
    uint8_t alarm = alarm_on();

    g_tick10++;

    if (alarm)
    {
        if ((g_tick10 % 20u) == 0u) LED_PORT->ODR ^= (1u << LED_PIN);   /* 200ms 快闪 */
    }
    else
    {
        if ((g_tick10 % 100u) == 0u) LED_PORT->ODR ^= (1u << LED_PIN);  /* 1s 慢闪 */
    }

    /* 按键：按下为低，两次间隔至少 300ms（消抖 + 防连击） */
    if (((KEY_PORT->IDR & (1u << KEY_PIN)) == 0u) && ((g_tick10 - g_lastkey) > 30u))
    {
        g_lastkey = g_tick10;
        g_page ^= 1u;
        app_draw();
    }
}

int main(void)
{
    uint16_t i;

    /* --- 时钟与引脚 --- */
    RCC->APB2ENR |= (1u << 2) | (1u << 3) | (1u << 6);   /* GPIOA/B/E */

    LED_PORT->CRL &= ~(0xFu << (LED_PIN * 4));           /* PB5 推挽输出 2MHz */
    LED_PORT->CRL |=  (0x2u << (LED_PIN * 4));
    LED_PORT->BSRR = (1u << LED_PIN);                    /* 高电平 = 灭 */

    KEY_PORT->CRL &= ~(0xFu << (KEY_PIN * 4));           /* PE4 上拉输入 */
    KEY_PORT->CRL |=  (0x8u << (KEY_PIN * 4));
    KEY_PORT->ODR |=  (1u << KEY_PIN);

    /* --- 外设 --- */
    UART1_Init(115200);
    OLED_Init();
    DHT11_Init();

    /* --- 开机画面 --- */
    OLED_Clear();
    OLED_ShowString(10, 16, "ENV STATION", 1);
    OLED_ShowString(10, 30, "F103ZE", 1);
    OLED_ShowString(10, 44, "DHT11 PA1", 1);
    OLED_Refresh();

    printf("\r\n===== ENV STATION READY =====\r\n");
    /* 自检：DHT11 空闲时数据线应被上拉为高。打印 0 说明接线/供电有问题，不是代码问题 */
    printf("PA1 idle=%d (expect 1)\r\n", (DHT_PORT->IDR & DHT_BIT) ? 1 : 0);
    /* 自检：把阈值打出来，一眼就能确认烧进去的程序是哪一版 */
    printf("TH: T>%d T<%d H>%d\r\n", TH_TEMP_HI, TH_TEMP_LO, TH_HUMI_HI);
    printf("T=temp,H=humi,state\r\n");

    for (;;)
    {
        g_ok = DHT11_Read(&g_t, &g_h);

        if (g_ok)
        {
            if (g_t > g_tmax) g_tmax = g_t;
            if (g_t < g_tmin) g_tmin = g_t;
            if (g_h > g_hmax) g_hmax = g_h;
            if (g_h < g_hmin) g_hmin = g_h;
            printf("T=%2d,H=%2d,%s\r\n", g_t, g_h, alarm_on() ? "ALARM" : "OK");
        }
        else
        {
            g_err++;
            printf("#%d ERR\r\n", (int)g_err);
        }

        app_draw();

        /* 采样间隔里继续跑心跳和按键，别用死等 */
        for (i = 0; i < (SAMPLE_MS / 10); i++)
        {
            delay_ms(10);
            idle_10ms();
        }
    }
}
