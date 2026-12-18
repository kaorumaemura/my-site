/*
 * plc_asm.c : ニモニック → 16ビット命令 の変換（パソコン専用）
 *
 * 書き方（1行に1命令。大文字・小文字は区別しない。# から行末はコメント）
 *   LD / LDN / AND / ANDN / OR / ORN  <ビット>
 *   OUT / SET / RST                   <ビット>
 *   ANDB / ORB / END                  （ビット指定なし）
 *   TMR Tn 値     T0〜T7 は 10ms 単位、T8〜T15 は 100ms 単位（値 1〜255）
 *   CNT Cn 値     値 1〜255
 *   JMP  *ラベル / 行番号      無条件
 *   JMPZ *ラベル / 行番号      reg が 0 のとき
 *   *ラベル                    ラベルの定義（その行だけに書く）
 *
 * ビットの書き方
 *   X0〜X7 / Y0〜Y7 / M0〜M207 / T0〜T15 / C0〜C15、
 *   または数字 0〜255（10進、0x で16進）
 */
#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include "plc.h"
#include "plc_asm.h"

/* 命令の引数の形 */
#define ARG_NONE  0   /* なし                 */
#define ARG_BIT   1   /* ビット               */
#define ARG_OUT   2   /* 書き込むビット（T/C 不可） */
#define ARG_TMR   3   /* Tn 値                */
#define ARG_CNT   4   /* Cn 値                */
#define ARG_JMP   5   /* ラベル / 行番号      */

static const struct {
    const char *name;
    uint8_t     op;
    uint8_t     arg;
    uint8_t     cond;     /* JMP の条件 */
} optab[] = {
    { "END",  OP_END,  ARG_NONE, 0 },
    { "OUT",  OP_OUT,  ARG_OUT,  0 },
    { "LD",   OP_LD,   ARG_BIT,  0 },
    { "LDN",  OP_LDN,  ARG_BIT,  0 },
    { "AND",  OP_AND,  ARG_BIT,  0 },
    { "ANDN", OP_ANDN, ARG_BIT,  0 },
    { "OR",   OP_OR,   ARG_BIT,  0 },
    { "ORN",  OP_ORN,  ARG_BIT,  0 },
    { "ANDB", OP_ANDB, ARG_NONE, 0 },
    { "ORB",  OP_ORB,  ARG_NONE, 0 },
    { "CNT",  OP_CNT,  ARG_CNT,  0 },
    { "RST",  OP_RST,  ARG_BIT,  0 },
    { "SET",  OP_SET,  ARG_OUT,  0 },
    { "TMR",  OP_TMR,  ARG_TMR,  0 },
    { "JMP",  OP_JMP,  ARG_JMP,  JMP_ALWAYS },
    { "JMPZ", OP_JMP,  ARG_JMP,  JMP_ZERO },
};
#define OPTAB_N  (sizeof(optab) / sizeof(optab[0]))

/* 数字を読む（hex=1 なら 0x 付きの16進も可。先頭 0 でも8進にはしない）
   全部が数字でなければ -1 */
static long parse_number(const char *s, int hex)
{
    char *end;
    long v;
    int base = 10;

    if (hex && s[0] == '0' && (s[1] == 'X' || s[1] == 'x')) {
        s += 2;
        base = 16;
        if (!isxdigit((unsigned char)*s))
            return -1;
    } else if (!isdigit((unsigned char)*s)) {
        return -1;
    }
    v = strtol(s, &end, base);
    if (*end != '\0')
        return -1;
    return v;
}

/* ビット名をビット番号にする。エラーなら -1 */
static int parse_bit(const char *s, char *err, size_t errlen)
{
    static const struct { char c; int base; int count; } names[] = {
        { 'X', 0,          8 },
        { 'Y', 8,          8 },
        { 'M', 16,         PLC_M_COUNT },
        { 'T', PLC_BIT_T0, PLC_T_COUNT },
        { 'C', PLC_BIT_C0, PLC_C_COUNT },
    };
    size_t i;
    long n;

    for (i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        if (s[0] != names[i].c)
            continue;
        n = parse_number(s + 1, 0);
        if (n < 0) {
            snprintf(err, errlen, "ビット名がおかしい: '%s'", s);
            return -1;
        }
        if (n >= names[i].count) {
            snprintf(err, errlen, "%c は %c0〜%c%d: '%s'",
                     names[i].c, names[i].c, names[i].c, names[i].count - 1, s);
            return -1;
        }
        return names[i].base + (int)n;
    }

    n = parse_number(s, 1);
    if (n < 0) {
        snprintf(err, errlen, "ビットの指定がおかしい: '%s'", s);
        return -1;
    }
    if (n > 255) {
        snprintf(err, errlen, "ビット番号は 0〜255: '%s'", s);
        return -1;
    }
    return (int)n;
}

/* Tn / Cn の番号を読む。エラーなら -1 */
static int parse_tc(char c, const char *s, char *err, size_t errlen)
{
    long n = (s[0] == c) ? parse_number(s + 1, 0) : -1;
    if (n < 0 || n > 15) {
        snprintf(err, errlen, "%c0〜%c15 を書く: '%s'", c, c, s);
        return -1;
    }
    return (int)n;
}

/* ラベル名として正しいか（* のあとに英数字か _） */
static int valid_label(const char *s, char *err, size_t errlen)
{
    size_t len = strlen(s), i;
    if (len < 2 || len >= PLC_LABEL_LEN) {
        snprintf(err, errlen, "ラベルは * のあとに 1〜%d 文字: '%s'", PLC_LABEL_LEN - 2, s);
        return 0;
    }
    for (i = 1; i < len; i++) {
        if (!isalnum((unsigned char)s[i]) && s[i] != '_') {
            snprintf(err, errlen, "ラベルに使えない文字がある: '%s'", s);
            return 0;
        }
    }
    return 1;
}

int plc_asm_line(const char *text, plc_line_t *out, char *err, size_t errlen)
{
    char buf[256];
    char *tok[4];
    int ntok = 0, want, bit, n;
    long v;
    char *p;
    size_t i;

    out->kind = PLC_LINE_EMPTY;
    out->inst = 0;
    out->label[0] = '\0';

    strncpy(buf, text, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    if ((p = strchr(buf, '#')) != NULL)      /* コメントを消す */
        *p = '\0';
    for (p = buf; *p; p++)                   /* 大文字にそろえる */
        *p = (char)toupper((unsigned char)*p);

    for (p = strtok(buf, " \t\r\n"); p != NULL; p = strtok(NULL, " \t\r\n")) {
        if (ntok == 4)
            break;
        tok[ntok++] = p;
    }
    if (ntok == 0)
        return 0;

    /* ラベルの定義 */
    if (tok[0][0] == '*') {
        if (ntok > 1) {
            snprintf(err, errlen, "ラベルの行には命令を書かない: '%s'", tok[1]);
            return -1;
        }
        if (!valid_label(tok[0], err, errlen))
            return -1;
        out->kind = PLC_LINE_LABEL;
        strcpy(out->label, tok[0]);
        return 0;
    }

    for (i = 0; i < OPTAB_N; i++)
        if (strcmp(tok[0], optab[i].name) == 0)
            break;
    if (i == OPTAB_N) {
        snprintf(err, errlen, "知らない命令: '%s'", tok[0]);
        return -1;
    }

    /* 引数の数を確かめる */
    switch (optab[i].arg) {
    case ARG_NONE: want = 0; break;
    case ARG_TMR:
    case ARG_CNT:  want = 2; break;
    default:       want = 1; break;
    }
    if (ntok - 1 < want) {
        if (optab[i].arg == ARG_TMR || optab[i].arg == ARG_CNT)
            snprintf(err, errlen, "%s は「%s %cn 値」と書く", optab[i].name,
                     optab[i].name, optab[i].arg == ARG_TMR ? 'T' : 'C');
        else if (optab[i].arg == ARG_JMP)
            snprintf(err, errlen, "%s には飛び先（*ラベル か 行番号）が必要", optab[i].name);
        else
            snprintf(err, errlen, "%s にはビットの指定が必要", optab[i].name);
        return -1;
    }
    if (ntok - 1 > want) {
        if (want == 0)
            snprintf(err, errlen, "%s にはビットを付けない: '%s'", optab[i].name, tok[1]);
        else
            snprintf(err, errlen, "余分なものがある: '%s'", tok[want + 1]);
        return -1;
    }

    out->kind = PLC_LINE_INST;
    switch (optab[i].arg) {
    case ARG_NONE:
        out->inst = PLC_INST(optab[i].op, 0);
        break;

    case ARG_BIT:
    case ARG_OUT:
        if ((bit = parse_bit(tok[1], err, errlen)) < 0)
            return -1;
        if (optab[i].arg == ARG_OUT && bit >= PLC_BIT_T0) {
            snprintf(err, errlen, "%s で T / C には書けない（TMR / CNT / RST を使う）: '%s'",
                     optab[i].name, tok[1]);
            return -1;
        }
        out->inst = PLC_INST(optab[i].op, bit);
        break;

    case ARG_TMR:
    case ARG_CNT:
        if ((n = parse_tc(optab[i].arg == ARG_TMR ? 'T' : 'C', tok[1], err, errlen)) < 0)
            return -1;
        v = parse_number(tok[2], 1);
        if (v < 1 || v > 255) {
            snprintf(err, errlen, "設定値は 1〜255: '%s'", tok[2]);
            return -1;
        }
        out->inst = PLC_TC(optab[i].op, n, v);
        break;

    case ARG_JMP:
        if (tok[1][0] == '*') {
            if (!valid_label(tok[1], err, errlen))
                return -1;
            out->kind = PLC_LINE_INST_LABEL;
            strcpy(out->label, tok[1]);
            out->inst = PLC_JMP(optab[i].cond, 0);
        } else {
            v = parse_number(tok[1], 1);
            if (v < 0 || v >= PLC_MAX_LINES) {
                snprintf(err, errlen, "飛び先は *ラベル か 行番号 0〜%d: '%s'",
                         PLC_MAX_LINES - 1, tok[1]);
                return -1;
            }
            out->inst = PLC_JMP(optab[i].cond, v);
        }
        break;
    }
    return 0;
}

/* ---- ファイル全体 ---- */

typedef struct {
    char name[PLC_LABEL_LEN];
    int  addr;      /* 命令の番号 */
    int  lineno;    /* ファイルの行番号 */
} label_t;

typedef struct {
    int  addr;      /* JMP 命令の番号 */
    int  lineno;
    char name[PLC_LABEL_LEN];
} fixup_t;

#define MAX_LABELS  256

static int find_label(const label_t *lab, int nlab, const char *name)
{
    int i;
    for (i = 0; i < nlab; i++)
        if (strcmp(lab[i].name, name) == 0)
            return i;
    return -1;
}

int plc_asm_file(const char *path, uint16_t *prog, int max, FILE *errfp)
{
    static label_t lab[MAX_LABELS];
    static fixup_t fix[PLC_MAX_LINES];
    static int     jmp_lineno[PLC_MAX_LINES];   /* 数字で飛ぶ JMP の行番号（0 = なし） */
    FILE *fp;
    char line[256];
    char err[160];
    int lineno = 0, n = 0, errors = 0, nlab = 0, nfix = 0;
    int too_long = 0, i;

    if (max > PLC_MAX_LINES)
        max = PLC_MAX_LINES;
    if ((fp = fopen(path, "r")) == NULL) {
        fprintf(errfp, "%s: 開けません\n", path);
        return -1;
    }

    /* 1回目: 命令にしながら、ラベルの場所と参照を集める */
    while (fgets(line, sizeof(line), fp) != NULL) {
        plc_line_t r;
        size_t len = strlen(line);

        if (too_long) {                     /* 長すぎる行の続きは読み捨てる */
            if (len > 0 && line[len - 1] == '\n')
                too_long = 0;
            continue;
        }
        lineno++;
        if (len == sizeof(line) - 1 && line[len - 1] != '\n' && !feof(fp)) {
            fprintf(errfp, "%s:%d: 行が長すぎる（%d 文字まで）\n",
                    path, lineno, (int)sizeof(line) - 2);
            errors++;
            too_long = 1;
            continue;
        }

        if (plc_asm_line(line, &r, err, sizeof(err)) < 0) {
            fprintf(errfp, "%s:%d: %s\n", path, lineno, err);
            errors++;
            continue;
        }

        if (r.kind == PLC_LINE_LABEL) {
            int k = find_label(lab, nlab, r.label);
            if (k >= 0) {
                fprintf(errfp, "%s:%d: ラベル %s は %d 行目でも使っている\n",
                        path, lineno, r.label, lab[k].lineno);
                errors++;
            } else if (nlab >= MAX_LABELS) {
                fprintf(errfp, "%s:%d: ラベルが多すぎる（%d 個まで）\n", path, lineno, MAX_LABELS);
                errors++;
            } else {
                strcpy(lab[nlab].name, r.label);
                lab[nlab].addr   = n;
                lab[nlab].lineno = lineno;
                nlab++;
            }
            continue;
        }
        if (r.kind == PLC_LINE_EMPTY)
            continue;

        if (n >= max) {
            fprintf(errfp, "%s:%d: 命令が多すぎる（%d 行まで）\n", path, lineno, max);
            errors++;
            break;
        }
        if (r.kind == PLC_LINE_INST_LABEL) {
            fix[nfix].addr   = n;
            fix[nfix].lineno = lineno;
            strcpy(fix[nfix].name, r.label);
            nfix++;
        }
        jmp_lineno[n] = (r.kind == PLC_LINE_INST && (r.inst >> 12) == OP_JMP) ? lineno : 0;
        prog[n++] = r.inst;
    }
    fclose(fp);

    /* 最後が END でなければ足す */
    if (errors == 0 && (n == 0 || (prog[n - 1] >> 12) != OP_END)) {
        if (n >= max) {
            fprintf(errfp, "%s: END を足す場所がない（%d 行まで）\n", path, max);
            return -1;
        }
        fprintf(errfp, "%s: 警告: 最後が END ではないので END を足しました\n", path);
        jmp_lineno[n] = 0;
        prog[n++] = PLC_INST(OP_END, 0);
    }

    /* 2回目: ラベルの行番号を埋める */
    for (i = 0; i < nfix; i++) {
        int k = find_label(lab, nlab, fix[i].name);
        if (k < 0) {
            fprintf(errfp, "%s:%d: ラベル %s がない\n", path, fix[i].lineno, fix[i].name);
            errors++;
            continue;
        }
        if (lab[k].addr >= n) {
            fprintf(errfp, "%s:%d: ラベル %s（%d 行目）のあとに命令がない\n",
                    path, fix[i].lineno, fix[i].name, lab[k].lineno);
            errors++;
            continue;
        }
        prog[fix[i].addr] |= (uint16_t)lab[k].addr;
        if (lab[k].addr <= fix[i].addr)
            fprintf(errfp, "%s:%d: 警告: 後ろに戻る JUMP（%s）。1スキャン %d 命令を越えるとエラー停止\n",
                    path, fix[i].lineno, fix[i].name, PLC_MAX_EXEC);
    }

    /* 数字で書いた飛び先がプログラムの中か */
    for (i = 0; i < n; i++) {
        int to;
        if (jmp_lineno[i] == 0)
            continue;
        to = prog[i] & 0x3FF;
        if (to >= n) {
            fprintf(errfp, "%s:%d: 飛び先 %d がプログラムの外（命令は 0〜%d）\n",
                    path, jmp_lineno[i], to, n - 1);
            errors++;
        } else if (to <= i) {
            fprintf(errfp, "%s:%d: 警告: 後ろに戻る JUMP（%d）。1スキャン %d 命令を越えるとエラー停止\n",
                    path, jmp_lineno[i], to, PLC_MAX_EXEC);
        }
    }

    if (errors) {
        fprintf(errfp, "%s: エラー %d 個\n", path, errors);
        return -1;
    }
    return n;
}
