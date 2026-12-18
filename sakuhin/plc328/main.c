/*
 * 自作PLC 328 版（ATmega328P・内蔵 8MHz）
 * 段階 3: スキャン（入力を読む → ラダーを実行 → 出力に書く）。タイマー・カウンター・ウォッチドッグ
 *
 * ピン
 *   X0〜X7 : PB0〜PB5、PD2、PD3（内蔵プルアップ。押すと Low = 1）。10ms ごとに読み、3 回同じなら決まり
 *   Y0〜Y7 : PD4〜PD7、PC0〜PC3（OUT_INV=0 は 1 = High、OUT_INV=1 は 1 = Low）
 *   RUN LED: PC5（28 番ピン）。点灯 = RUN、点滅 = エラー（PLC・WDT・NOPROG）、消灯 = STOP
 *   UART0  : PD0 = RXD、PD1 = TXD。9600 ボー 8N1
 *
 * ラダーのインタプリタ（plc.c・plc.h）と EEPROM の形（plc_eep.h）は 8 点版（product-plc）と同じ。
 * EEPROM は 1KB なので最大 508 行。
 *
 * 動き
 *   - 電源を入れたときは STOP。EEPROM に正しいラダーがあれば RAM に読む
 *   - STOP 中の RUN コマンドで、EEPROM のラダーを読み直し、メモリ（M・T・C・Y）を 0 にしてから動き出す
 *   - RUN 中は、スキャンのたびに X を写し → plc_scan() → Y を出力に書く
 *   - STOP 中・エラー停止中は全出力 OFF
 *   - 1 スキャンの命令数が上限を越えたら、エラー停止（PLC）。STOP → RUN で戻る
 *   - ウォッチドッグ（250ms）で再起動したときは STOP で始め、エラー（WDT）を出す。RUN で消える
 *
 * シリアルのコマンド（1 行ずつ。大文字・小文字どちらでもよい。数は 16 進。改行は CR か LF）
 *   RUN            → OK RUN          正しいラダーがなければ NG NOPROG。RUN 中なら何もしない
 *   （PC4 = 基板の SW11 は使わない。浮かないようにプルアップだけ入れる）
 *   STOP           → OK STOP
 *   V              → OK PLC328 <RUN|STOP> <NONE|PLC|WDT|NOPROG> <VALID|BAD|NONE> 行数 CRC
 *                    （RUN 中はスキャンを止めないよう、ヘッダーだけ見る）
 *   I              → OK I <X> <Y>    今の入力 X0〜X7・出力 Y0〜Y7（2 けたの 16 進、bit0 = X0・Y0）
 *   W 行番号 命令  → OK W 行番号     RAM に受ける（STOP のときだけ）
 *                    W 0000 で新しく始まり、そのあとは次の行か、同じ行の送り直しだけ受け付ける
 *                    W・E で NG を返したら受信は取りやめ（W 0000 からやり直し）
 *   E 行数 CRC     → OK E 行数 CRC   RAM の CRC を確かめてから EEPROM に書く（STOP のときだけ）
 *                    書く順番: ヘッダーの印を消す → ラダー → 読み直して確かめる → ヘッダー（印は最後）
 *   R 行番号       → OK R 行番号 命令   EEPROM から読む
 *   NG の理由: CMD SYNTAX RANGE RUN ORDER COUNT CRC VERIFY NOPROG LONG OVERFLOW
 * 受けた文字はそのまま送り返す（エコー）。BS（0x08・0x7F）で 1 字消せる。
 * PC のツール（plcsend）は、OK・NG で始まらない行（エコーなど）を読み飛ばす。
 */
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/eeprom.h>
#include <avr/wdt.h>
#include <util/crc16.h>
#include <stdint.h>
#include <util/setbaud.h>
#include "plc.h"
#include "plc_eep.h"

/* 10ms = F_CPU / 64 / 100 カウント（8MHz → 1249） */
#define TIMER1_TOP ((F_CPU / 64UL / 100UL) - 1)
#if TIMER1_TOP > 65535
#error "F_CPU が大きすぎて Timer1 の分周 64 では 10ms を作れない"
#endif

/* ---------- 起動のすぐあと: ウォッチドッグを止める ---------- */
static uint8_t mcusr_saved __attribute__((section(".noinit")));   /* .bss は .init3 のあとで 0 にされるので */

void early_init(void) __attribute__((naked, used, section(".init3")));
void early_init(void)
{
    mcusr_saved = MCUSR;
    MCUSR = 0;                             /* WDRF を消してから止める（消さないと止まらない） */
    wdt_disable();
}

/* ---------- 出力 ---------- */
#if OUT_INV
#define OUT_LEVEL(on) (!(on))   /* 負論理（リレーモジュール）: 1 = Low */
#else
#define OUT_LEVEL(on) (on)      /* 正論理（LED）: 1 = High */
#endif

#define RUN_LED PC5

/* Y0〜Y7 をまとめて書く（bit0 = Y0） */
static void write_outputs(uint8_t y)
{
    uint8_t lv = OUT_LEVEL(1) ? y : (uint8_t)~y;
    uint8_t s = SREG;
    cli();                                 /* PORTC は RUN LED と同じポートなので、割り込みで乱れないように */
    PORTD = (uint8_t)((PORTD & 0x0F) | ((lv & 0x0F) << 4));   /* Y0〜Y3 = PD4〜PD7 */
    PORTC = (uint8_t)((PORTC & 0xF0) | ((lv >> 4) & 0x0F));   /* Y4〜Y7 = PC0〜PC3 */
    SREG = s;
}

static void port_init(void)
{
    /* 入力 X0〜X5 = PB0〜PB5、X6・X7 = PD2・PD3。内蔵プルアップ */
    DDRB  &= (uint8_t)~0x3F;
    PORTB |= 0x3F;
    DDRD  &= (uint8_t)~((1 << PD2) | (1 << PD3));
    PORTD |= (1 << PD2) | (1 << PD3);

    /* PC4（基板の SW11。今は使わない）は浮かないようにプルアップ */
    DDRC  &= (uint8_t)~(1 << PC4);
    PORTC |= (1 << PC4);

    /* 出力は先に OFF のレベルにしてから出力にする（リレーが一瞬 ON にならないように） */
    write_outputs(0);
    PORTC &= (uint8_t)~(1 << RUN_LED);
    DDRD |= 0xF0;
    DDRC |= 0x0F | (1 << RUN_LED);
}

/* 入力ピンを読む（1 = ON = Low。bit0 = X0） */
static uint8_t read_pins(void)
{
    uint8_t b = (uint8_t)(PINB & 0x3F);                       /* X0〜X5 */
    uint8_t d = (uint8_t)((PIND >> PD2) & 0x03);              /* X6・X7 */
    return (uint8_t)~(b | (uint8_t)(d << 6));
}

/* ---------- 10ms の割り込み: タイマーを進め、入力を読む ---------- */
static volatile uint8_t in_x;              /* 決まった X0〜X7（1 = ON） */
static volatile uint8_t blink;             /* 250ms ごとに 0・1 */

ISR(TIMER1_COMPA_vect)
{
    static uint8_t x1, x2, blink_cnt;
    uint8_t x0 = read_pins();
    uint8_t same = (uint8_t)~((x0 ^ x1) | (x0 ^ x2));        /* 3 回同じだったビット */

    plc_tick_10ms();
    in_x = (uint8_t)((in_x & ~same) | (x0 & same));
    x2 = x1;
    x1 = x0;
    if (++blink_cnt >= 25) {
        blink_cnt = 0;
        blink ^= 1;
    }
}

static void timer1_init(void)
{
    TCCR1A = 0;
    TCCR1B = (1 << WGM12) | (1 << CS11) | (1 << CS10);       /* CTC、分周 64 */
    OCR1A  = (uint16_t)TIMER1_TOP;
    TIMSK1 = (1 << OCIE1A);
}

/* ---------- UART（受信も送信も割り込み + リングバッファ。送るあいだもスキャンを止めない） ---------- */
#define RX_SIZE 64                         /* 2 のべき */
#define TX_SIZE 128                        /* 2 のべき */
static volatile uint8_t rx_buf[RX_SIZE], rx_head, rx_tail, rx_overflow;
static volatile uint8_t tx_buf[TX_SIZE], tx_head, tx_tail;

ISR(USART_RX_vect)
{
    uint8_t c = UDR0;
    uint8_t h = (uint8_t)((rx_head + 1) & (RX_SIZE - 1));
    if (h != rx_tail) {
        rx_buf[rx_head] = c;
        rx_head = h;
    } else {
        rx_overflow = 1;                   /* いっぱい。捨てて、次の行で NG OVERFLOW */
    }
}

ISR(USART_UDRE_vect)
{
    if (tx_head == tx_tail) {
        UCSR0B &= (uint8_t)~(1 << UDRIE0); /* 送るものがなくなった */
        return;
    }
    UDR0 = tx_buf[tx_tail];
    tx_tail = (uint8_t)((tx_tail + 1) & (TX_SIZE - 1));
}

static void uart_init(void)
{
    UBRR0H = UBRRH_VALUE;
    UBRR0L = UBRRL_VALUE;
#if USE_2X
    UCSR0A |= (1 << U2X0);
#else
    UCSR0A &= (uint8_t)~(1 << U2X0);
#endif
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);               /* 8N1 */
    UCSR0B = (1 << RXEN0) | (1 << TXEN0) | (1 << RXCIE0);
}

static int16_t uart_getc(void)             /* 来ていなければ -1 */
{
    if (rx_tail == rx_head)
        return -1;
    uint8_t c = rx_buf[rx_tail];
    rx_tail = (uint8_t)((rx_tail + 1) & (RX_SIZE - 1));
    return c;
}

static void uart_putc(char c)
{
    uint8_t h = (uint8_t)((tx_head + 1) & (TX_SIZE - 1));
    while (h == tx_tail)                   /* いっぱいなら空くまで待つ（ふつうは起きない） */
        wdt_reset();
    tx_buf[tx_head] = (uint8_t)c;
    tx_head = h;
    UCSR0B |= (1 << UDRIE0);
}

static void uart_puts(const char *s)
{
    while (*s)
        uart_putc(*s++);
}

static void uart_hex2(uint8_t v)           /* 前に空白をつけて 2 けたの 16 進 */
{
    static const char hex[] = "0123456789ABCDEF";
    uart_putc(' ');
    uart_putc(hex[(v >> 4) & 15]);
    uart_putc(hex[v & 15]);
}

static void uart_hex4(uint16_t v)          /* 前に空白をつけて 4 けたの 16 進 */
{
    uart_hex2((uint8_t)(v >> 8));
    static const char hex[] = "0123456789ABCDEF";
    uart_putc(hex[(v >> 4) & 15]);
    uart_putc(hex[v & 15]);
}

static void reply_ng(const char *why)
{
    uart_puts("NG ");
    uart_puts(why);
    uart_puts("\r\n");
}

/* ---------- 1 行ためる ---------- */
#define LINE_MAX 40
static char    line[LINE_MAX];
static uint8_t line_len, line_long;

/* 1 行そろったら 1 を返す。受けた文字はエコーする */
static uint8_t read_line(void)
{
    int16_t c;
    while ((c = uart_getc()) >= 0) {
        if (c == '\r' || c == '\n') {
            if (line_len == 0 && !line_long)
                continue;                  /* 空行（CRLF の LF など）は読み捨てる */
            uart_puts("\r\n");
            line[line_len] = '\0';
            line_len = 0;
            return 1;
        }
        if (c == 0x08 || c == 0x7F) {      /* BS */
            if (line_len > 0) {
                line_len--;
                uart_puts("\b \b");
            }
            continue;
        }
        if (line_len < LINE_MAX - 1) {
            if (c >= 'a' && c <= 'z')
                c -= 'a' - 'A';
            line[line_len++] = (char)c;
            uart_putc((char)c);
        } else {
            line_long = 1;                 /* 長すぎる行は、改行まで読み捨てて NG LONG */
        }
    }
    return 0;
}

static uint8_t streq(const char *a, const char *b)
{
    while (*a && *a == *b) {
        a++;
        b++;
    }
    return *a == *b;
}

/* 16 進の数（1〜4 けた）を読む。読めなければ -1 */
static int32_t parse_hex(const char **pp)
{
    const char *p = *pp;
    int32_t v = 0;
    uint8_t digits = 0;

    while (*p == ' ')
        p++;
    for (;;) {
        char c = *p;
        uint8_t d;
        if (c >= '0' && c <= '9')      d = (uint8_t)(c - '0');
        else if (c >= 'A' && c <= 'F') d = (uint8_t)(c - 'A' + 10);
        else break;
        if (++digits > 4)
            return -1;
        v = (v << 4) | d;
        p++;
    }
    if (digits == 0 || (*p != '\0' && *p != ' '))
        return -1;
    *pp = p;
    return v;
}

static uint8_t at_end(const char *p)
{
    while (*p == ' ')
        p++;
    return *p == '\0';
}

/* ---------- ラダー（EEPROM ↔ RAM） ---------- */
static uint16_t prog_ram[PLC_EEP_LINES];   /* 実行用。STOP 中は受信のバッファにも使う */
static uint16_t prog_len;                  /* RAM にある正しいラダーの行数（0 = なし） */

/* plc.c が命令を読むところ。ラダーの外は END */
uint16_t plc_fetch(uint16_t ln)
{
    if (ln >= prog_len)
        return PLC_INST(OP_END, 0);
    return prog_ram[ln];
}

/* ヘッダーを読む。正しければ 1 */
static uint8_t eep_header(uint16_t *n, uint16_t *crc)
{
    uint8_t h[PLC_EEP_HDR_SIZE];
    uint16_t len, c, nc;

    eeprom_read_block(h, (const void *)PLC_EEP_HDR_ADDR, sizeof(h));
    if (h[0] != PLC_EEP_MAGIC0 || h[1] != PLC_EEP_MAGIC1)
        return 0;
    len = (uint16_t)((h[2] << 8) | h[3]);
    c   = (uint16_t)((h[4] << 8) | h[5]);
    nc  = (uint16_t)((h[6] << 8) | h[7]);
    if (len == 0 || len > PLC_EEP_LINES || (uint16_t)~c != nc)
        return 0;
    *n = len;
    *crc = c;
    return 1;
}

/* EEPROM のラダー部分 n 行の CRC */
static uint16_t eep_crc(uint16_t n)
{
    const uint8_t *p = (const uint8_t *)0;
    uint16_t crc = PLC_CRC_INIT, i;
    for (i = 0; i < n * 2; i++) {
        if ((i & 127) == 0)
            wdt_reset();
        crc = _crc_ccitt_update(crc, eeprom_read_byte(p++));
    }
    return crc;
}

/* 正しいラダーを RAM に読む。正しくなければ 0（prog_len = 0） */
static uint8_t load_program(void)
{
    const uint8_t *p = (const uint8_t *)0;
    uint16_t n, crc, c = PLC_CRC_INIT, i;

    prog_len = 0;
    if (!eep_header(&n, &crc))
        return 0;
    for (i = 0; i < n; i++) {
        uint8_t hi, lo;
        if ((i & 63) == 0)
            wdt_reset();
        hi = eeprom_read_byte(p++);
        lo = eeprom_read_byte(p++);
        c = _crc_ccitt_update(c, hi);
        c = _crc_ccitt_update(c, lo);
        prog_ram[i] = (uint16_t)((hi << 8) | lo);
    }
    if (c != crc)
        return 0;
    prog_len = n;
    return 1;
}

/* 1 バイト書く（同じ値なら書かない）。1 バイト最大 3.4ms なので、そのたびにウォッチドッグを戻す */
static void ee_put(uint16_t addr, uint8_t v)
{
    wdt_reset();
    eeprom_update_byte((uint8_t *)addr, v);
}

/* RAM の n 行を EEPROM に書く。読み直しとヘッダーまで正しければ 1 */
static uint8_t commit_program(uint16_t n, uint16_t crc)
{
    uint8_t h[PLC_EEP_HDR_SIZE];
    uint16_t i, n2, crc2;
    int8_t k;

    /* 1. 先にヘッダーの印を消す（途中で電源が切れても「正しい」にならない） */
    ee_put(PLC_EEP_HDR_ADDR + 0, 0xFF);
    ee_put(PLC_EEP_HDR_ADDR + 1, 0xFF);
    /* 2. ラダー（ビッグエンディアン） */
    for (i = 0; i < n; i++) {
        ee_put((uint16_t)(i * 2),     (uint8_t)(prog_ram[i] >> 8));
        ee_put((uint16_t)(i * 2 + 1), (uint8_t)(prog_ram[i] & 0xFF));
    }
    /* 3. 読み直して確かめる */
    if (eep_crc(n) != crc)
        return 0;
    /* 4. ヘッダー（後ろから書き、印 'P' 'L' を最後にする） */
    plc_eep_make_header(h, n, crc);
    for (k = PLC_EEP_HDR_SIZE - 1; k >= 0; k--)
        ee_put((uint16_t)(PLC_EEP_HDR_ADDR + k), h[k]);
    wdt_reset();
    return eep_header(&n2, &crc2) && n2 == n && crc2 == crc;
}

/* ---------- 状態 ---------- */
static uint8_t  running;                   /* 1 = RUN */
static uint8_t  noprog;                    /* RUN にしようとしたが正しいラダーがなかった */
static uint8_t  wdt_error;                 /* ウォッチドッグで再起動した */
static uint8_t  sess_active;               /* W 0000 から始まった受信の途中 */
static uint16_t sess_count;                /* 受けた行数 */
static uint8_t  out_y;                     /* 今出している Y（1 = ON） */

/* ---------- コマンド ---------- */
static void sess_ng(const char *why)       /* W・E のまちがい: 受信を取りやめる */
{
    sess_active = 0;
    reply_ng(why);
}

static void cmd_run(void)
{
    if (running) {                         /* RUN 中の RUN は何もしない（メモリを 0 にしてやり直さない） */
        uart_puts("OK RUN\r\n");
        return;
    }
    sess_active = 0;                       /* 受信の途中なら取りやめ（prog_ram を使うので） */
    wdt_error = 0;
    if (!load_program()) {                 /* EEPROM から読み直す */
        noprog = 1;
        running = 0;
        reply_ng("NOPROG");
        return;
    }
    plc_init();                            /* M・T・C・Y を 0 にし、エラーを消す */
    noprog = 0;
    running = 1;
    uart_puts("OK RUN\r\n");
}

static void cmd_version(void)
{
    uint16_t n = 0, crc = 0;
    const char *prog = " NONE";

    uart_puts("OK PLC328");
    uart_puts(running ? " RUN" : " STOP");
    uart_puts(plc_error ? " PLC" : wdt_error ? " WDT" : noprog ? " NOPROG" : " NONE");
    if (eep_header(&n, &crc))              /* RUN 中はヘッダーだけ（スキャンを止めない） */
        prog = (running || eep_crc(n) == crc) ? " VALID" : " BAD";
    else
        n = crc = 0;
    uart_puts(prog);
    uart_hex4(n);
    uart_hex4(crc);
    uart_puts("\r\n");
}

static void cmd_write(const char *p)       /* W 行番号 命令 */
{
    int32_t a, b;

    if (running) { sess_ng("RUN"); return; }
    if ((a = parse_hex(&p)) < 0 || (b = parse_hex(&p)) < 0 || !at_end(p)) {
        sess_ng("SYNTAX");
        return;
    }
    if (a >= PLC_EEP_LINES) { sess_ng("RANGE"); return; }
    if (a == 0) {                          /* 新しく始める */
        sess_active = 1;
        sess_count = 0;
        prog_len = 0;                      /* RAM のラダーは受信に使うので、なしにする */
    }
    if (!sess_active) { sess_ng("ORDER"); return; }
    if (a == sess_count) {
        prog_ram[a] = (uint16_t)b;
        sess_count++;
    } else if (a + 1 == sess_count) {      /* 同じ行の送り直し */
        prog_ram[a] = (uint16_t)b;
    } else {
        sess_ng("ORDER");
        return;
    }
    uart_puts("OK W");
    uart_hex4((uint16_t)a);
    uart_puts("\r\n");
}

static void cmd_end(const char *p)         /* E 行数 CRC */
{
    int32_t a, b;

    if (running) { sess_ng("RUN"); return; }
    if ((a = parse_hex(&p)) < 0 || (b = parse_hex(&p)) < 0 || !at_end(p)) {
        sess_ng("SYNTAX");
        return;
    }
    if (!sess_active || a == 0 || a != sess_count) { sess_ng("COUNT"); return; }
    if (plc_crc16_prog(prog_ram, (uint16_t)a) != (uint16_t)b) {
        sess_ng("CRC");                    /* EEPROM には触っていない */
        return;
    }
    sess_active = 0;
    if (!commit_program((uint16_t)a, (uint16_t)b)) {
        reply_ng("VERIFY");                /* ヘッダーの印は消えたまま → RUN しない */
        return;
    }
    prog_len = (uint16_t)a;                /* RAM のラダーは EEPROM と同じ */
    noprog = 0;
    uart_puts("OK E");
    uart_hex4((uint16_t)a);
    uart_hex4((uint16_t)b);
    uart_puts("\r\n");
}

static void cmd_read(const char *p)        /* R 行番号 */
{
    int32_t a;
    const uint8_t *ee;

    if ((a = parse_hex(&p)) < 0 || !at_end(p)) { reply_ng("SYNTAX"); return; }
    if (a >= PLC_EEP_LINES) { reply_ng("RANGE"); return; }
    ee = (const uint8_t *)(uint16_t)(a * 2);
    uart_puts("OK R");
    uart_hex4((uint16_t)a);
    uart_hex4((uint16_t)((eeprom_read_byte(ee) << 8) | eeprom_read_byte(ee + 1)));
    uart_puts("\r\n");
}

static void do_command(void)
{
    if (line_long) {
        line_long = 0;
        sess_active = 0;
        reply_ng("LONG");
        return;
    }
    if (rx_overflow) {
        rx_overflow = 0;
        sess_active = 0;
        reply_ng("OVERFLOW");
        return;
    }
    if (streq(line, "RUN"))  { cmd_run(); return; }
    if (streq(line, "STOP")) {
        running = 0;
        uart_puts("OK STOP\r\n");
        return;
    }
    if (line[1] != '\0' && line[1] != ' ') {   /* 1 文字のコマンドのあとは空白 */
        reply_ng("CMD");
        return;
    }
    switch (line[0]) {
    case 'V':
        if (!at_end(line + 1)) { reply_ng("SYNTAX"); return; }
        cmd_version();
        return;
    case 'I':
        if (!at_end(line + 1)) { reply_ng("SYNTAX"); return; }
        uart_puts("OK I");
        uart_hex2(in_x);
        uart_hex2(out_y);
        uart_puts("\r\n");
        return;
    case 'W': cmd_write(line + 1); return;
    case 'E': cmd_end(line + 1);   return;
    case 'R': cmd_read(line + 1);  return;
    default:  reply_ng("CMD");     return;
    }
}

int main(void)
{
    wdt_error = (mcusr_saved & (1 << WDRF)) ? 1 : 0;

    port_init();
    timer1_init();
    uart_init();
    plc_init();
    load_program();                        /* EEPROM に正しいラダーがあれば RAM に読む */
    wdt_enable(WDTO_250MS);
    sei();
    uart_puts(wdt_error ? "\r\nPLC328 READY WDT" : "\r\nPLC328 READY");
    if (prog_len) {
        uart_puts(" LADDER");
        uart_hex4(prog_len);
    } else {
        uart_puts(" NOLADDER");
    }
    uart_puts("\r\n");

    for (;;) {
        uint8_t led;

        wdt_reset();

        /* スキャン: 入力を読む → ラダーを実行 → 出力に書く */
        if (running) {
            memory[X(0) >> 3] = in_x;      /* スキャンの最初に 1 回だけ写す */
            plc_scan();
            out_y = plc_error ? 0 : memory[Y(0) >> 3];
        } else {
            out_y = 0;
        }
        write_outputs(out_y);

        if (read_line())                   /* 1 回に 1 行だけ */
            do_command();

        /* RUN LED: 点灯 = RUN、点滅 = エラー、消灯 = STOP */
        if (plc_error || wdt_error || noprog)
            led = blink;
        else
            led = running;
        if (led)
            PORTC |= (1 << RUN_LED);
        else
            PORTC &= (uint8_t)~(1 << RUN_LED);
    }
}
