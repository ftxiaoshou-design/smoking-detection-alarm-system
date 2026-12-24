/* =========================================================================
 * 基于51单片机的可燃气体（烟雾）检测与报警系统
 * —— AT 指令版：ESP-12F 只当 WiFi 模块，不需要烧录任何 ESP 固件
 *
 * 功能:
 *   1) 有烟雾 且 感知到人 -> 报警
 *   2) 烟雾浓度过高       -> 报警（无论有无人，优先级更高）
 *   3) 网页端显示实时烟雾浓度 + 历史报警记录
 *
 * 网页实现方式（关键）:
 *   ESP-12F 跑出厂 AT 固件，开 AP 热点 + TCP 服务器(80端口)。
 *   浏览器访问 192.168.4.1 时，ESP 从串口吐出:
 *       +IPD,<id>,<len>:GET / HTTP/1.1 ...
 *   51 用串口中断状态机解析出 id，回:
 *       AT+CIPSEND=<id>,<长度>   ->  等 '>'  ->  HTTP/1.1 200 + HTML
 *   HTML 放在 code 区(Flash)，5 个 '?' 占位符由 51 填入实时数值，
 *   长度在运行时精确计算，保证 AT+CIPSEND 的字节数不出错。
 *   历史报警记录由网页 JS 存浏览器 localStorage（报警上升沿追加一条，
 *   最多 50 条、掉电不丢、可一键清空），51 的 512B RAM 完全不占用。
 *
 * ---------------- 接线（全部共地，与原方案相比只多一根线） ----------------
 *   MQ-2 (丝印朝上、四针朝下, 左->右 AO DO GND VCC):
 *       AO -> 51板 J52 的 AIN3 针 ; DO 悬空 ; GND -> GND ; VCC -> 5V
 *       (务必拔掉 J52 上 DAC1-AIN3 的短接片!)
 *   板载 XPT2046 (丝印 "AD/DA ->P34-P37", U8):
 *       DIN->P3.4 ; CS->P3.5 ; CLK->P3.6 ; DOUT->P3.7  (板内已连)
 *   HS-S38A: S -> P1.1 ; HW-508: S -> P1.0
 *   ESP-12F 转接板:
 *       RX  <- 51 P3.1(TXD) 串 1KΩ         (原有)
 *       TX  -> 51 P3.0(RXD)                (★新增, AT 双向通信必需)
 *       5V  -> 5V ; GND -> GND              (建议外部 5V/2A)
 *
 *   ★★ 51 板 USB 口运行时不能接电脑！板载 CH340 与 P3.0/P3.1 相连，
 *      会抢占串口导致 AT 通信失败。烧 51 程序时才插 USB，烧完拔掉，
 *      改用外部 5V/2A 给 51 板 DC 口（或面包板 5V 轨）供电。
 *
 * ---------------- 上电前只需用电脑做一次 ESP 配置 ----------------
 *   用 USB-TTL 接 ESP（TXD->RX, RXD->TX, GND 共地），串口助手 115200，
 *   勾"发送新行"，依次发（这是正常模式下的 AT 指令，不需要下载模式/烧录）：
 *       AT                                   -> OK (确认出厂 AT 固件还在)
 *       AT+CWMODE=2                          -> AP 模式
 *       AT+CWSAP="GasAlarm-51","12345678",11,3
 *       AT+CIOBAUD=4800                      -> 降到 51 的 4800 并保存
 *      （新版本 AT 固件若 CIOBAUD 不认，改发 AT+UART_DEF=4800,8,1,0,0）
 *   之后串口助手也要改 4800 才能继续对话。AT+CWMODE / CWSAP / CIOBAUD
 *   都写入 flash，只需配置一次；AT+CIPMUX / CIPSERVER 由本程序每次上电发送。
 *
 * ---------------- 晶振与波特率 ----------------
 *   默认 12MHz + SMOD=1 -> BAUD 4800, TH1=0xF3，误差仅 0.16%
 *      （SMOD=1 让波特率翻倍，是 12MHz 晶振下无损跑到 4800 的关键；
 *        若 SMOD=0 想跑 4800，TH1=0xF9 误差 -7%，AT 固件会通信不稳）
 *   若晶振为 11.0592MHz -> FOSC 改 11059200UL、BAUD 改 9600UL，
 *      TH1 自动算出 0xFA（零误差），ESP 也要设 9600。
 *   ★ ESP 的 AT 串口波特率必须与 BAUD 完全一致，否则网页永远打不开。
 * ========================================================================= */
#include <reg52.h>
#include <intrins.h>

#define uchar unsigned char
#define uint  unsigned int

/* ---------------- 晶振与串口波特率 ---------------- */
#define FOSC      12000000UL
#define BAUD      4800UL
#define TH1_VAL   (uchar)(256 - (FOSC / 12UL / 16UL / BAUD))  /* SMOD=1, 波特率翻倍 */

/* ---------------- IO 引脚定义 ---------------- */
sbit BUZZER   = P1^0;
sbit PIR      = P1^1;
sbit ADC_DIN  = P3^4;
sbit ADC_CS   = P3^5;
sbit ADC_CLK  = P3^6;
sbit ADC_DOUT = P3^7;

#define XPT_CMD_AIN3  0xE4
#define BUZZER_ON   (BUZZER = 1)
#define BUZZER_OFF  (BUZZER = 0)

/* ---------------- 阈值与标定 ---------------- */
#define SMOKE_TH    70
#define HIGH_TH    150
#define HYST        10
#define ADC_ZERO    15
#define ADC_FULL   220

/* ---------------- 全局状态 ---------------- */
static uchar g_adc = 0, g_pct = 0, g_pir = 0;
static uchar g_alarm = 0, g_reason = 0;
static uchar g_smoke_latch = 0, g_high_latch = 0;

/* ---------------- 串口接收状态机 ---------------- */
#define RX_IDLE  0
#define RX_ID    1
#define RX_LEN   2
#define RX_DATA  3
#define PROMPT_TIMEOUT  200      /* 200 x 5ms = 1s 等 '>' */

static uchar code RX_PAT[] = "+IPD,";
static uchar rx_state = RX_IDLE;
static uchar rx_match = 0, rx_id = 0;
static uint  rx_len = 0, rx_remain = 0;
static volatile uchar g_req_flag = 0;
static uchar g_req_id = 0;
static volatile uchar g_prompt = 0;
static volatile uchar g_tx_done = 0;
static uchar g_rx_idle = 0;

/* ---------------- AT 命令与网页模板（全部存 Flash/code 区） ---------------- */
static uchar code CRLF[]        = "\r\n";
static uchar code AT_MUX[]      = "AT+CIPMUX=1\r\n";
static uchar code AT_SERVER[]   = "AT+CIPSERVER=1,80\r\n";
static uchar code AT_SEND[]     = "AT+CIPSEND=";
static uchar code AT_CLOSE[]    = "AT+CIPCLOSE=";

static uchar code HTTP_HEAD[] =
    "HTTP/1.1 200 OK\r\n"
    "Content-Type: text/html; charset=utf-8\r\n"
    "Connection: close\r\n\r\n";

/* '@' 占位符共 5 个，依次 = g_alarm, g_reason, g_pct, g_adc, g_pir
 * 模板为纯 ASCII：中文用 JS 的 \uXXXX 转义，避免 Keil C51 源码编码问题；
 * 用 '@' 而不用 '?' 是为了避开 JS 里三元运算符的 '?' */
static uchar code PAGE[] =
"<!doctype html><meta charset=utf-8><meta http-equiv=refresh content=8><title>GasAlarm</title><p id=b></p><p id"
"=s></p><table id=t></table><button onclick=\"localStorage.h='[]';location.reload()\" id=c></button><script>funct"
"ion q(x){return document.getElementById(x)}var A=@,R=@,C=@,D=@,P=@,h=JSON.parse(localStorage.h||'[]'),l=+(loca"
"lStorage.l||0);if(A&&!l)h.unshift([Date().slice(0,24),R==2?'\\u6D53\\u5EA6\\u8FC7\\u9AD8':'\\u6709\\u70DF\\u4E14\\u670"
"9\\u4EBA',D,C]);localStorage.l=A;if(h.length>50)h.length=50;localStorage.h=JSON.stringify(h);q('b').textContent"
"=A?'\\u26A0 \\u62A5\\u8B66\\u4E2D':'\\u7CFB\\u7EDF\\u6B63\\u5E38';q('s').textContent='\\u6D53\\u5EA6 '+C+'% | ADC '+D+' "
"| '+(D*5/255).toFixed(2)+'V | '+(P?'\\u6709\\u4EBA':'\\u65E0\\u4EBA');q('c').textContent='\\u6E05\\u7A7A\\u8BB0\\u5F55"
"';q('t').innerHTML=h.length?h.map(x=>'<tr><td>'+x.join('</td><td>')+'</td></tr>').join(''):'<tr><td>\\u6682\\u65"
"E0\\u8BB0\\u5F55';</script>";

/* ---------------- 基础延时 ---------------- */
void delay_ms(uint ms)
{
    uint i, j;
    for (i = 0; i < ms; i++)
        for (j = 0; j < 120; j++)
            _nop_();
}

/* ---------------- 串口（中断接收 + 中断清 TI 的发送） ---------------- */
void uart_init(void)
{
    TMOD = (TMOD & 0x0F) | 0x20;
    TH1  = TH1_VAL;
    TL1  = TH1_VAL;
    PCON |= 0x80;     /* SMOD=1，12MHz 下 4800bps 零失配 */
    TR1  = 1;
    SCON = 0x50;      /* 8N1, REN=1 允许接收 */
    ES   = 1;         /* 串口中断 */
    EA   = 1;
}

void uart_putc(uchar c)
{
    g_tx_done = 0;
    SBUF = c;
    while (!g_tx_done);   /* TI 由中断服务程序清除并置 g_tx_done */
}

void uart_puts_code(uchar code *s)
{
    while (*s) uart_putc(*s++);
}

/* 变长十进制（不带前导 0），返回位数；emit=1 时同时发送 */
uchar put_dec(uchar v, uchar emit)
{
    if (v >= 100) {
        if (emit) { uart_putc(v / 100 + '0'); uart_putc((v / 10) % 10 + '0'); uart_putc(v % 10 + '0'); }
        return 3;
    }
    if (v >= 10) {
        if (emit) { uart_putc(v / 10 + '0'); uart_putc(v % 10 + '0'); }
        return 2;
    }
    if (emit) uart_putc(v + '0');
    return 1;
}

void put_uint(uint v)
{
    uchar s[5], i = 0;
    if (!v) { uart_putc('0'); return; }
    while (v) { s[i++] = (uchar)(v % 10) + '0'; v /= 10; }
    while (i) uart_putc(s[--i]);
}

/* 串口中断：解析 +IPD,<id>,<len>:<data>，并检测 CIPSEND 的 '>' 提示符 */
void uart_isr(void) interrupt 4
{
    uchar c;
    if (TI) { TI = 0; g_tx_done = 1; }
    if (RI) {
        RI = 0;
        c = SBUF;
        g_rx_idle = 0;
        if (c == '>') g_prompt = 1;
        switch (rx_state) {
        case RX_IDLE:
            if (c == RX_PAT[rx_match]) {
                rx_match++;
                if (rx_match == 5) { rx_state = RX_ID; rx_match = 0; }
            } else {
                rx_match = (c == '+') ? 1 : 0;
            }
            break;
        case RX_ID:
            if (c >= '0' && c <= '9') { rx_id = c - '0'; rx_len = 0; rx_state = RX_LEN; }
            else rx_state = RX_IDLE;
            break;
        case RX_LEN:
            /* 格式为 +IPD,<id>,<len>:  —— id 与 len 之间还有一个逗号，忽略它 */
            if (c >= '0' && c <= '9') rx_len = rx_len * 10 + (c - '0');
            else if (c == ':') {
                rx_remain = rx_len;
                rx_state = rx_remain ? RX_DATA : RX_IDLE;
            } else if (c != ',') rx_state = RX_IDLE;
            break;
        case RX_DATA:
            if (rx_remain) rx_remain--;
            if (!rx_remain) {
                g_req_id = rx_id;
                g_req_flag = 1;
                rx_state = RX_IDLE;
            }
            break;
        }
    }
}

/* ---------------- 网页长度计算与发送（长度必须精确） ---------------- */
uchar field_value(uchar i)
{
    switch (i) {
    case 0: return g_alarm;
    case 1: return g_reason;
    case 2: return g_pct;
    case 3: return g_adc;
    case 4: return g_pir;
    }
    return 0;
}

uint code_strlen(uchar code *s)
{
    uint n = 0;
    while (*s++) n++;
    return n;
}

uint page_len(void)
{
    uchar code *p = PAGE;
    uint n = code_strlen(HTTP_HEAD);
    uchar i = 0;
    while (*p) {
        if (*p == '@') { n += put_dec(field_value(i), 0); i++; }
        else n++;
        p++;
    }
    return n;
}

void page_send(void)
{
    uchar code *p = PAGE;
    uchar i = 0;
    uart_puts_code(HTTP_HEAD);
    while (*p) {
        if (*p == '@') { put_dec(field_value(i), 1); i++; }
        else uart_putc(*p);
        p++;
    }
}

/* 收到一次 HTTP 请求后回一个完整页面 */
void send_page(uchar id)
{
    uint t;
    uart_puts_code(AT_SEND);
    uart_putc(id + '0');
    uart_putc(',');
    put_uint(page_len());
    uart_puts_code(CRLF);

    g_prompt = 0;
    for (t = 0; t < PROMPT_TIMEOUT && !g_prompt; t++) delay_ms(5);
    if (!g_prompt) return;          /* ESP 没给 '>'，放弃本次请求 */

    page_send();                    /* 约 2 秒 @4800bps，期间采集暂停 */
    delay_ms(600);                  /* 等 ESP 回 "SEND OK" 再发下一条命令 */
    uart_puts_code(AT_CLOSE);       /* 用完关闭连接，释放 id */
    uart_putc(id + '0');
    uart_puts_code(CRLF);
}

/* ---------------- XPT2046 12位 ADC ---------------- */
void xpt2046_write(uchar dat)
{
    uchar i;
    ADC_CLK = 0;
    for (i = 0; i < 8; i++) {
        ADC_DIN = (dat & 0x80) ? 1 : 0;
        dat <<= 1;
        ADC_CLK = 1; _nop_();
        ADC_CLK = 0; _nop_();
    }
}

uint xpt2046_read(uchar cmd)
{
    uint dat = 0;
    uchar i;
    ADC_CLK = 0;
    ADC_CS  = 0;
    xpt2046_write(cmd);
    for (i = 6; i > 0; i--);
    ADC_CLK = 0; _nop_();
    ADC_CLK = 1; _nop_();
    for (i = 0; i < 12; i++) {
        dat <<= 1;
        ADC_CLK = 1; _nop_();
        ADC_CLK = 0; _nop_();
        dat |= (uint)ADC_DOUT;
    }
    ADC_CS  = 1;
    ADC_DIN = 1;
    return dat;
}

uchar read_adc_filtered(void)
{
    uint sum = 0;
    uchar i;
    for (i = 0; i < 4; i++) {
        sum += xpt2046_read(XPT_CMD_AIN3);
        delay_ms(2);
    }
    return (uchar)(sum >> 6);       /* 12位 4次平均后缩放到 0~255 */
}

uchar adc_to_pct(uchar adc)
{
    int v;
    if (adc <= ADC_ZERO) return 0;
    v = (int)adc - ADC_ZERO;
    if (v > (ADC_FULL - ADC_ZERO)) v = ADC_FULL - ADC_ZERO;
    return (uchar)(v * 100 / (ADC_FULL - ADC_ZERO));
}

/* ---------------- 报警状态机 ---------------- */
void update_alarm(void)
{
    if (!g_smoke_latch) { if (g_adc >= SMOKE_TH) g_smoke_latch = 1; }
    else                { if (g_adc < SMOKE_TH - HYST) g_smoke_latch = 0; }
    if (!g_high_latch)  { if (g_adc >= HIGH_TH)  g_high_latch = 1; }
    else                { if (g_adc < HIGH_TH - HYST)  g_high_latch = 0; }

    if (g_high_latch)          { g_alarm = 1; g_reason = 2; }  /* 浓度过高 */
    else if (g_smoke_latch && g_pir) { g_alarm = 1; g_reason = 1; }  /* 有烟+有人 */
    else                       { g_alarm = 0; g_reason = 0; }
}

/* ---------------- ESP 上电初始化（这两条每次上电都要发） ---------------- */
void esp_init(void)
{
    uart_puts_code(AT_MUX);
    delay_ms(800);
    uart_puts_code(AT_SERVER);
    delay_ms(800);
}

/* ---------------- 主程序 ---------------- */
void main(void)
{
    uchar tick = 0;
    uchar beep_on = 0;

    BUZZER_OFF;
    PIR = 1;
    ADC_CS = 1; ADC_CLK = 0; ADC_DIN = 1;
    uart_init();

    delay_ms(6000);       /* 等 ESP AT 固件启动完成（本延时实测约为标称的 1/3） */
    esp_init();

    while (1)
    {
        g_adc = read_adc_filtered();
        g_pct = adc_to_pct(g_adc);
        g_pir = PIR;
        update_alarm();

        if (g_alarm) {
            beep_on = !beep_on;
            if (beep_on) BUZZER_ON; else BUZZER_OFF;
        } else {
            beep_on = 0;
            BUZZER_OFF;
        }

        /* 有网页请求就回一个页面（历史记录由浏览器 localStorage 保存） */
        if (g_req_flag) {
            g_req_flag = 0;
            send_page(g_req_id);
        }

        /* 1.6 秒无串口数据则复位接收状态机，防止 +IPD 长度没收全时卡死 */
        if (++g_rx_idle > 8) {
            rx_state = RX_IDLE;
            rx_match = 0;
            g_rx_idle = 0;
        }
        tick++;
        delay_ms(200);
    }
}
