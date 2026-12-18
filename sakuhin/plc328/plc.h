/*
 * plc.h : ラダー図インタプリタ（PC / AVR 共通）
 *
 * 1命令 = 16ビット（上位4ビットが命令コード）
 *   ふつうの命令      : [op:4][0:4][ビット番号:8]
 *   TMR / CNT         : [op:4][番号 n:4][設定値:8]
 *   JMP / JMPZ (0xF)  : [1111][条件:2][行番号:10]   条件 00=JMP 01=JMPZ
 *
 * メモリ（ビット番号）
 *   0〜7     : 入力 X0〜X7
 *   8〜15    : 出力 Y0〜Y7
 *   16〜223  : 内部リレー M0〜M207
 *   224〜239 : タイマー接点 T0〜T15
 *   240〜255 : カウンター接点 C0〜C15
 */
#ifndef PLC_H
#define PLC_H

#include <stdint.h>

/* ---- 命令コード ---- */
#define OP_END   0x0  /* スキャン終了                              */
#define OP_OUT   0x1  /* reg をビットに書く（reg は保持）          */
#define OP_LD    0x2  /* reg を PUSH し、A接点を reg に            */
#define OP_LDN   0x3  /* reg を PUSH し、B接点を reg に            */
#define OP_AND   0x4  /* reg &=  接点                              */
#define OP_ANDN  0x5  /* reg &= !接点                              */
#define OP_OR    0x6  /* reg |=  接点                              */
#define OP_ORN   0x7  /* reg |= !接点                              */
#define OP_ANDB  0x8  /* PULL した値と reg の論理積                */
#define OP_ORB   0x9  /* PULL した値と reg の論理和                */
#define OP_CNT   0xA  /* カウンター（reg の立ち上がりで +1）       */
#define OP_RST   0xB  /* reg=1 ならビットを 0（C/T は値も 0 に）   */
#define OP_SET   0xC  /* reg=1 ならビットを 1                      */
#define OP_TMR   0xD  /* オンディレイタイマー                      */
/* 0xE は予約 */
#define OP_JMP   0xF  /* JMP / JMPZ                                */

#define JMP_ALWAYS  0  /* 無条件          */
#define JMP_ZERO    1  /* reg が 0 のとき */
/* 条件 2, 3 は未使用（0xFFFF = 消去済み EEPROM はここに当たり、スキャン終了） */

/* ---- 命令を組み立てるマクロ ---- */
#define PLC_INST(op, bit)  ((uint16_t)((((uint16_t)(op) & 0x0F) << 12) | ((bit) & 0xFF)))
#define PLC_TC(op, n, val) ((uint16_t)((((uint16_t)(op) & 0x0F) << 12) | (((n) & 0x0F) << 8) | ((val) & 0xFF)))
#define PLC_JMP(cond, line) ((uint16_t)(0xF000 | (((cond) & 3) << 10) | ((line) & 0x3FF)))

/* ---- ビット番号 ---- */
#define X(n)  (0   + (n))
#define Y(n)  (8   + (n))
#define M(n)  (16  + (n))
#define T(n)  (224 + (n))
#define C(n)  (240 + (n))
#define PLC_BIT_T0  224
#define PLC_BIT_C0  240

#define PLC_M_COUNT  208
#define PLC_T_COUNT  16
#define PLC_C_COUNT  16
#define PLC_T_FAST   8     /* T0〜T7 は 10ms 単位、T8〜T15 は 100ms 単位 */

/* ---- メモリ・状態 ---- */
#define PLC_MEM_BYTES  32
extern uint8_t  memory[PLC_MEM_BYTES];
extern uint16_t plc_timer[PLC_T_COUNT];   /* 今の値（10ms 単位）   */
extern uint8_t  plc_counter[PLC_C_COUNT]; /* 今の値               */
extern uint8_t  plc_error;                /* 0 以外ならエラー停止 */

#define PLC_ERR_NONE       0
#define PLC_ERR_EXEC_LIMIT 1   /* 1スキャンの実行数が上限を越えた */

/* END が無いプログラムで暴走しないための上限（EEPROM 2KB = 1024 行） */
#define PLC_MAX_LINES  1024
/* 1スキャンで実行する命令数の上限（後ろへの JUMP の無限ループ対策） */
#define PLC_MAX_EXEC   2048

/* すべてを 0 に戻す（電源投入時の状態） */
void    plc_init(void);

/* ビット操作 */
uint8_t plc_get_bit(uint8_t bit);
void    plc_set_bit(uint8_t bit, uint8_t val);

/* 10ms ごとに呼ぶ（AVR ではタイマー割り込みから） */
void    plc_tick_10ms(void);

/* 1回スキャンする。実行した命令の数を返す */
uint16_t plc_scan(void);

/* プログラムの読み出し（PC / AVR の入口側で実装する） */
uint16_t plc_fetch(uint16_t line);

#endif /* PLC_H */
