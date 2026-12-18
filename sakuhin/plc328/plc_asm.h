/*
 * plc_asm.h : ニモニック → 16ビット命令 の変換（パソコン専用）
 *             コンバーター plcasm とシミュレーター plc_sim の両方で使う
 */
#ifndef PLC_ASM_H
#define PLC_ASM_H

#include <stdio.h>
#include <stdint.h>

#define PLC_LABEL_LEN  32

/* 1行を解析した結果 */
typedef struct {
    int      kind;                      /* 下の PLC_LINE_xxx */
    uint16_t inst;                      /* 命令（JMP でラベルを使うときは行番号 0 のまま） */
    char     label[PLC_LABEL_LEN];      /* ラベルの定義 / JMP のラベル（* を含む） */
} plc_line_t;

#define PLC_LINE_EMPTY      0   /* 空行・コメントだけ           */
#define PLC_LINE_INST       1   /* 命令                         */
#define PLC_LINE_INST_LABEL 2   /* ラベルに飛ぶ JMP / JMPZ      */
#define PLC_LINE_LABEL      3   /* ラベルの定義（*L1 だけの行） */

/*
 * 1行を解析する。
 *   戻り値  0 : 成功（*out に結果）
 *          -1 : エラー（err に理由を書く）
 */
int plc_asm_line(const char *text, plc_line_t *out, char *err, size_t errlen);

/*
 * ファイル全体を変換する。エラー・警告は「ファイル名:行番号: 理由」の形で errfp に出す。
 * 最後が END でなければ、警告を出して END を足す。
 *   戻り値  命令の数（エラーがあれば -1）
 */
int plc_asm_file(const char *path, uint16_t *prog, int max, FILE *errfp);

#endif /* PLC_ASM_H */
