/*
 * plc.c : ラダー図インタプリタ本体（PC / AVR 共通）
 *         標準ライブラリ（stdint.h）以外に依存しない
 */
#include "plc.h"

uint8_t  memory[PLC_MEM_BYTES];
uint16_t plc_timer[PLC_T_COUNT];
uint8_t  plc_counter[PLC_C_COUNT];
uint8_t  plc_error;

static uint16_t cnt_prev;             /* CNT の前回の reg（立ち上がり検出用） */
static volatile uint8_t tick_count;   /* 割り込みで +1 するだけ（8ビットなので AVR でも1回で読み書きできる） */
static uint8_t tick_last;             /* 前のスキャンで読んだ tick_count */

void plc_init(void)
{
    uint8_t i;
    for (i = 0; i < PLC_MEM_BYTES; i++) memory[i] = 0;
    for (i = 0; i < PLC_T_COUNT; i++)   plc_timer[i] = 0;
    for (i = 0; i < PLC_C_COUNT; i++)   plc_counter[i] = 0;
    cnt_prev  = 0;
    plc_error = PLC_ERR_NONE;
    tick_last = tick_count;
}

void plc_tick_10ms(void)
{
    tick_count++;
}

uint8_t plc_get_bit(uint8_t bit)
{
    return (uint8_t)((memory[bit >> 3] >> (bit & 7)) & 1);
}

void plc_set_bit(uint8_t bit, uint8_t val)
{
    uint8_t mask = (uint8_t)(1 << (bit & 7));
    if (val)
        memory[bit >> 3] |= mask;
    else
        memory[bit >> 3] &= (uint8_t)~mask;   /* ^= ではなく &= ~mask */
}

uint16_t plc_scan(void)
{
    uint8_t  reg   = 0;   /* 演算結果（0 か 1）          */
    uint8_t  stack = 0;   /* 1ビット×8段のスタック      */
    uint16_t line  = 0;
    uint16_t exec;
    uint8_t  elapsed;     /* 前のスキャンから進んだ 10ms の数 */

    if (plc_error)
        return 0;

    elapsed    = (uint8_t)(tick_count - tick_last);   /* 255 tick（2.55秒）までの間隔なら正しい */
    tick_last += elapsed;

    for (exec = 0; exec < PLC_MAX_EXEC; exec++) {
        uint16_t inst;
        uint8_t  op, bit, n;

        if (line >= PLC_MAX_LINES)
            return exec;
        inst = plc_fetch(line++);
        op   = (uint8_t)(inst >> 12);                  /* END の判定は opcode で */
        bit  = (uint8_t)(inst & 0xFF);                 /* ビット番号 / 設定値 */
        n    = (uint8_t)((inst >> 8) & 0x0F);          /* TMR / CNT の番号    */

        switch (op) {
        case OP_END:
            return exec;

        case OP_OUT:                                   /* reg は壊さない */
            plc_set_bit(bit, reg);
            break;

        case OP_LD:                                    /* PUSH してから reg に読む */
            stack = (uint8_t)((stack << 1) | reg);
            reg   = plc_get_bit(bit);
            break;
        case OP_LDN:
            stack = (uint8_t)((stack << 1) | reg);
            reg   = (uint8_t)(plc_get_bit(bit) ^ 1);
            break;

        case OP_AND:  reg &= plc_get_bit(bit);                  break;
        case OP_ANDN: reg &= (uint8_t)(plc_get_bit(bit) ^ 1);   break;
        case OP_OR:   reg |= plc_get_bit(bit);                  break;
        case OP_ORN:  reg |= (uint8_t)(plc_get_bit(bit) ^ 1);   break;

        case OP_ANDB:                                  /* PULL して論理積 */
            reg  &= (uint8_t)(stack & 1);
            stack >>= 1;
            break;
        case OP_ORB:                                   /* PULL して論理和 */
            reg  |= (uint8_t)(stack & 1);
            stack >>= 1;
            break;

        case OP_TMR: {                                 /* bit = 設定値 */
            uint16_t limit = (n < PLC_T_FAST) ? bit : (uint16_t)(bit * 10u);
            if (reg) {
                uint16_t v = (uint16_t)(plc_timer[n] + elapsed);
                plc_timer[n] = (v > limit) ? limit : v;
            } else {
                plc_timer[n] = 0;
            }
            plc_set_bit((uint8_t)(PLC_BIT_T0 + n), plc_timer[n] >= limit);
            break;
        }

        case OP_CNT: {                                 /* bit = 設定値 */
            uint16_t mask = (uint16_t)(1u << n);
            if (reg && !(cnt_prev & mask) && plc_counter[n] < bit)
                plc_counter[n]++;
            if (reg) cnt_prev |= mask;
            else     cnt_prev &= (uint16_t)~mask;
            plc_set_bit((uint8_t)(PLC_BIT_C0 + n), plc_counter[n] >= bit);
            break;
        }

        case OP_RST:
            if (reg) {
                if (bit >= PLC_BIT_C0)
                    plc_counter[bit - PLC_BIT_C0] = 0;
                else if (bit >= PLC_BIT_T0)
                    plc_timer[bit - PLC_BIT_T0] = 0;
                plc_set_bit(bit, 0);
            }
            break;

        case OP_SET:
            if (reg)
                plc_set_bit(bit, 1);
            break;

        case OP_JMP: {
            uint8_t cond = (uint8_t)((inst >> 10) & 3);
            if (cond == JMP_ALWAYS || (cond == JMP_ZERO && !reg))
                line = inst & 0x3FF;
            else if (cond != JMP_ZERO)                 /* 未使用の条件（0xFFFF など）はスキャン終了 */
                return exec;
            break;
        }

        default:                                       /* 未実装の命令はスキャン終了扱い */
            return exec;
        }
    }

    /* 実行数の上限を越えた → エラー停止（全出力 OFF） */
    plc_error = PLC_ERR_EXEC_LIMIT;
    memory[Y(0) >> 3] = 0;
    return exec;
}
