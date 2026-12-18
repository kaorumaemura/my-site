/*
 * plcsend.c : ladder.txt を変換して、シリアルで PLC 328 版（ATmega328P）の EEPROM に書き込む
 *             （8 点版 product-plc の plcsend を写して直したもの。PLC はエコーするので、OK・NG で始まらない行は読み飛ばす）
 *
 *   使い方: plcsend [-p ポート] [-b ボーレート] [-t 待ち時間ms] ladder.txt
 *           （標準: -p /dev/ttyUSB0 -b 9600 -t 1000）
 *
 *   流れ
 *     1. ladder.txt を変換する（まちがいがあれば、ここで止まる）
 *     2. V で PLC がいるか、STOP になっているかを確かめる（RUN なら止まる。STOP コマンドで止めてから送る）
 *     3. W で 1 行ずつ送る（PLC は RAM に受ける。まだ EEPROM は変わらない）
 *     4. E で行数と CRC を確かめ、PLC が EEPROM に書く
 *     5. R で全部読み直して、送ったものと同じか比べる
 *     6. V でもう一度確かめる
 *   途中で止まっても、4 より前なら EEPROM は前のラダーのまま。
 */
#define _DEFAULT_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include "plc.h"
#include "plc_asm.h"
#include "plc_eep.h"

static int fd = -1;
static int timeout_ms = 1000;
static const char *port = "/dev/ttyUSB0";

static long now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000L + ts.tv_nsec / 1000000L;
}

static speed_t baud_const(long b)
{
    switch (b) {
    case 1200:   return B1200;
    case 2400:   return B2400;
    case 4800:   return B4800;
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
    default:     return 0;
    }
}

static int open_port(const char *path, long baud)
{
    struct termios t;
    speed_t sp = baud_const(baud);

    if (sp == 0) {
        fprintf(stderr, "エラー: ボーレート %ld には対応していません（1200〜115200）\n", baud);
        return -1;
    }
    fd = open(path, O_RDWR | O_NOCTTY);
    if (fd < 0) {
        fprintf(stderr, "エラー: シリアルポート %s を開けません（%s）\n", path, strerror(errno));
        if (errno == EACCES)
            fprintf(stderr, "  dialout グループに入っているか確かめてください:\n"
                            "    sudo usermod -aG dialout $USER   （そのあとログインし直す）\n");
        else if (errno == ENOENT)
            fprintf(stderr, "  USB シリアルがつながっているか、ポート名（PORT=）が正しいか確かめてください\n");
        return -1;
    }
    if (tcgetattr(fd, &t) != 0) {
        fprintf(stderr, "エラー: %s はシリアルポートではないようです\n", path);
        return -1;
    }
    cfmakeraw(&t);
    t.c_cflag |= CLOCAL | CREAD;
    t.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS);
    t.c_cflag = (t.c_cflag & ~CSIZE) | CS8;            /* 8N1、フロー制御なし */
    t.c_cc[VMIN]  = 0;
    t.c_cc[VTIME] = 0;
    cfsetispeed(&t, sp);
    cfsetospeed(&t, sp);
    if (tcsetattr(fd, TCSANOW, &t) != 0) {
        fprintf(stderr, "エラー: %s の設定ができません（%s）\n", path, strerror(errno));
        return -1;
    }
    tcflush(fd, TCIOFLUSH);
    return 0;
}

/* 1行送って、返事を1行受ける。返事が無ければ -1 */
static int transact(char *reply, size_t rlen, int wait_ms, const char *fmt, ...)
{
    char cmd[64];
    va_list ap;
    size_t len, n = 0;
    long deadline;

    va_start(ap, fmt);
    vsnprintf(cmd, sizeof(cmd) - 2, fmt, ap);
    va_end(ap);
    len = strlen(cmd);
    cmd[len++] = '\r';
    cmd[len++] = '\n';

    if (write(fd, cmd, len) != (ssize_t)len) {
        fprintf(stderr, "\nエラー: シリアルに書けません（%s）\n", strerror(errno));
        exit(1);
    }

    deadline = now_ms() + wait_ms;
    for (;;) {
        struct pollfd pf = { fd, POLLIN, 0 };
        long left = deadline - now_ms();
        char c;
        ssize_t r;

        if (left <= 0)
            return -1;
        if (poll(&pf, 1, (int)left) <= 0)
            continue;
        r = read(fd, &c, 1);
        if (r < 0) {
            if (errno == EINTR || errno == EAGAIN)
                continue;
            fprintf(stderr, "\nエラー: シリアルから読めません（%s）\n", strerror(errno));
            exit(1);
        }
        if (r == 0) {                       /* 相手がいなくなった（pty など） */
            usleep(10000);
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (n == 0)
                continue;
            reply[n] = '\0';
            if (strncmp(reply, "OK ", 3) != 0 && strncmp(reply, "NG ", 3) != 0) {
                n = 0;                      /* エコーや起動の文字は読み飛ばす */
                continue;
            }
            return 0;
        }
        if (n < rlen - 1)
            reply[n++] = c;
    }
}

static void no_reply(const char *what, int wait_ms)
{
    fprintf(stderr, "\nエラー: PLC から返事がありません（%s を送ってから %d ms 待ちました）\n"
                    "  - ケーブルと PLC の電源を確かめてください\n"
                    "  - ポート（%s）とボーレートが PLC と合っているか確かめてください\n",
            what, wait_ms, port);
}

/* NG の理由を日本語にする */
static const char *ng_text(const char *reply)
{
    static const struct { const char *code, *text; } t[] = {
        { "NG RUN",      "PLC が RUN になっています。STOP コマンドで止めてから、もう一度実行してください" },
        { "NG ORDER",    "行の順番が合いません（通信が途中で乱れた可能性があります）。もう一度実行してください" },
        { "NG COUNT",    "行数が合いません（途中の行が届いていません）。もう一度実行してください" },
        { "NG CRC",      "送ったデータが途中でこわれました（CRC が合いません）。EEPROM は前のままです。もう一度実行してください" },
        { "NG VERIFY",   "EEPROM に正しく書けませんでした。PLC は今、有効なラダーがない状態です。もう一度実行し、"
                         "くり返すなら電源電圧や EEPROM の寿命を確かめてください" },
        { "NG RANGE",    "行番号が範囲の外です（最大 508 行）" },
        { "NG SYNTAX",   "コマンドの形がおかしいと言われました（通信が乱れた可能性があります）" },
        { "NG CMD",      "知らないコマンドだと言われました（PLC のプログラムが古い可能性があります）" },
        { "NG NOPROG",   "PLC に正しいラダーがありません" },
        { "NG LONG",     "コマンドが長すぎると言われました（通信が乱れた可能性があります）" },
        { "NG OVERFLOW", "PLC の受信が間に合いませんでした（通信が乱れた可能性があります）" },
    };
    size_t i;
    for (i = 0; i < sizeof(t) / sizeof(t[0]); i++)
        if (strncmp(reply, t[i].code, strlen(t[i].code)) == 0)
            return t[i].text;
    return NULL;
}

static void fail_reply(const char *what, const char *reply, int eeprom_untouched)
{
    const char *txt = ng_text(reply);
    if (txt)
        fprintf(stderr, "\nエラー: %s\n", txt);
    else
        fprintf(stderr, "\nエラー: %s に対して思わぬ返事が来ました: \"%s\"\n", what, reply);
    if (eeprom_untouched)
        fprintf(stderr, "  （PLC の EEPROM は前のラダーのままです）\n");
    exit(1);
}

/* V の返事を読む */
typedef struct {
    char state[8], err[8], prog[8];
    unsigned n, crc;
} plc_status_t;

static int get_status(plc_status_t *st, int eeprom_untouched)
{
    char reply[128];
    int tries;
    for (tries = 0; tries < 3; tries++) {
        if (transact(reply, sizeof(reply), timeout_ms, "V") == 0)
            break;
    }
    if (tries == 3) {
        no_reply("V", timeout_ms);
        exit(1);
    }
    if (sscanf(reply, "OK PLC328 %7s %7s %7s %x %x", st->state, st->err, st->prog, &st->n, &st->crc) != 5)
        fail_reply("V", reply, eeprom_untouched);
    return 0;
}

static const char *err_text(const char *e)
{
    if (!strcmp(e, "PLC"))    return "エラー停止中（1スキャンの命令数が上限を越えた）";
    if (!strcmp(e, "WDT"))    return "ウォッチドッグで再起動した";
    if (!strcmp(e, "NOPROG")) return "有効なラダーが無くて RUN できなかった";
    return "なし";
}

static void print_status(const char *title, const plc_status_t *st)
{
    printf("%s: %s, エラー %s, EEPROM のラダー ", title,
           strcmp(st->state, "RUN") ? "STOP" : "RUN", err_text(st->err));
    if (!strcmp(st->prog, "VALID"))
        printf("%u 行 (CRC %04X)\n", st->n, st->crc);
    else if (!strcmp(st->prog, "BAD"))
        printf("こわれている\n");
    else
        printf("なし\n");
}

static void usage(const char *me)
{
    fprintf(stderr, "使い方: %s [-p ポート] [-b ボーレート] [-t 待ち時間ms] [-d] ladder.txt\n"
                    "  標準: -p /dev/ttyUSB0 -b 9600 -t 1000\n"
                    "  -d : 送らずに、送るコマンド（W と E）を 1 行ずつ表示する\n", me);
    exit(2);
}

int main(int argc, char **argv)
{
    static uint16_t prog[PLC_EEP_LINES];
    char reply[128];
    long baud = 9600;
    int n, i, opt, e_wait, dry = 0;
    uint16_t crc;
    plc_status_t st;
    long t0;

    setvbuf(stdout, NULL, _IOLBF, 0);       /* エラー表示と順番が入れ替わらないように */
    while ((opt = getopt(argc, argv, "p:b:t:d")) != -1) {
        switch (opt) {
        case 'p': port = optarg; break;
        case 'b': baud = atol(optarg); break;
        case 't': timeout_ms = atoi(optarg); break;
        case 'd': dry = 1; break;
        default:  usage(argv[0]);
        }
    }
    if (optind != argc - 1 || timeout_ms < 50)
        usage(argv[0]);

    /* 1. 変換 */
    n = plc_asm_file(argv[optind], prog, PLC_EEP_LINES, stderr);
    if (n < 0) {
        fprintf(stderr, "ラダーにまちがいがあるので、送りませんでした\n");
        return 1;
    }
    crc = plc_crc16_prog(prog, (uint16_t)n);
    if (dry) {                              /* 送らずに、コマンドだけ出す（シミュレーターのテスト用） */
        for (i = 0; i < n; i++)
            printf("W %04X %04X\n", i, prog[i]);
        printf("E %04X %04X\n", n, crc);
        return 0;
    }
    printf("%s : %d 行, CRC %04X\n", argv[optind], n, crc);

    if (open_port(port, baud) < 0)
        return 1;
    usleep(100000);
    tcflush(fd, TCIFLUSH);

    /* 2. 状態 */
    get_status(&st, 1);
    print_status("PLC", &st);
    if (strcmp(st.state, "STOP") != 0) {
        fprintf(stderr, "エラー: PLC が RUN 中です。STOP コマンドで止めてから、もう一度実行してください\n"
                        "  （何も書き込んでいません）\n");
        return 1;
    }

    /* 3. W */
    t0 = now_ms();
    for (i = 0; i < n; i++) {
        int tries, ok = 0;
        char expect[32];
        snprintf(expect, sizeof(expect), "OK W %04X", i);
        for (tries = 0; tries < 3 && !ok; tries++) {     /* 返事が無ければ同じ行を送り直す */
            if (transact(reply, sizeof(reply), timeout_ms, "W %04X %04X", i, prog[i]) != 0)
                continue;
            if (strcmp(reply, expect) != 0)
                fail_reply("W", reply, 1);
            ok = 1;
        }
        if (!ok) {
            char what[32];
            snprintf(what, sizeof(what), "W %04X（3回）", i);
            no_reply(what, timeout_ms);
            fprintf(stderr, "  （%d / %d 行目で止まりました。PLC の EEPROM は前のラダーのままです）\n", i, n);
            return 1;
        }
        if (i % 16 == 15 || i == n - 1) {
            printf("\r送信中 %4d / %d 行", i + 1, n);
            fflush(stdout);
        }
    }
    printf("（%.1f 秒）\n", (now_ms() - t0) / 1000.0);

    /* 4. E（EEPROM に書くので、1 バイト 3.4ms × 全バイト + 余裕 だけ待つ） */
    e_wait = timeout_ms + (n * 2 + 16) * 4;
    printf("EEPROM に書き込み中...");
    fflush(stdout);
    if (transact(reply, sizeof(reply), e_wait, "E %04X %04X", n, crc) != 0) {
        no_reply("E", e_wait);
        fprintf(stderr, "  書き込みの途中で止まった可能性があります。PLC はそのとき「有効なラダーなし」になり、"
                        "RUN しません。もう一度実行してください\n");
        return 1;
    }
    {
        char expect[32];
        snprintf(expect, sizeof(expect), "OK E %04X %04X", n, crc);
        if (strcmp(reply, expect) != 0)
            fail_reply("E", reply, strncmp(reply, "NG VERIFY", 9) != 0);
    }
    printf(" OK\n");

    /* 5. R で読み直し */
    for (i = 0; i < n; i++) {
        unsigned a, v;
        if (transact(reply, sizeof(reply), timeout_ms, "R %04X", i) != 0) {
            no_reply("R", timeout_ms);
            fprintf(stderr, "  （書き込みは終わっていますが、読み直しで確かめられませんでした）\n");
            return 1;
        }
        if (sscanf(reply, "OK R %x %x", &a, &v) != 2 || a != (unsigned)i)
            fail_reply("R", reply, 0);
        if (v != prog[i]) {
            fprintf(stderr, "\nエラー: 読み直した %d 行目がちがいます（送った %04X、読んだ %04X）\n", i, prog[i], v);
            return 1;
        }
        if (i % 16 == 15 || i == n - 1) {
            printf("\r読み直し %4d / %d 行", i + 1, n);
            fflush(stdout);
        }
    }
    printf("  一致\n");

    /* 6. 最後にもう一度 */
    get_status(&st, 0);
    print_status("PLC", &st);
    if (strcmp(st.prog, "VALID") != 0 || st.n != (unsigned)n || st.crc != crc) {
        fprintf(stderr, "エラー: PLC のヘッダーが送ったラダーと合いません\n");
        return 1;
    }
    printf("書き込み完了。RUN コマンドで、新しいラダーで動き出します\n");
    return 0;
}
