/*
 * plc_eep.h : EEPROM の中身の決まり（PC / AVR 共通）
 *
 *   0x000〜0x3F7 : ラダー（1行2バイト、ビッグエンディアン）最大 508 行（ATmega328P の EEPROM は 1KB）
 *   0x3F8〜0x3FF : ヘッダー（8バイト）
 *       +0 'P'  +1 'L'      印（magic）
 *       +2 +3   行数        ビッグエンディアン（1〜508）
 *       +4 +5   CRC         ラダー部分（行数×2 バイト）の CRC-16
 *       +6 +7   ~CRC        CRC を反転したもの（ヘッダーがこわれていないかの確認）
 *
 *   ヘッダーが正しく、ラダー部分の CRC も合うときだけ「有効なラダー」として動かす。
 *   書き換えるときは、先に印を消し、ラダーを書いて読み直してから、最後に印を書く。
 *
 *   CRC-16 : 多項式 0x8408（CCITT のビット逆順）、初期値 0xFFFF、最後の反転なし。
 *            avr-libc の _crc_ccitt_update() と同じ。
 */
#ifndef PLC_EEP_H
#define PLC_EEP_H

#include <stdint.h>

#define PLC_EEP_LINES      508      /* ラダーの最大行数（328P）*/
#define PLC_EEP_HDR_ADDR   0x3F8    /* ヘッダーの番地（328P）*/
#define PLC_EEP_HDR_SIZE   8
#define PLC_EEP_MAGIC0     'P'
#define PLC_EEP_MAGIC1     'L'
#define PLC_CRC_INIT       0xFFFF

static inline uint16_t plc_crc16_update(uint16_t crc, uint8_t data)
{
    uint8_t i;
    crc ^= data;
    for (i = 0; i < 8; i++)
        crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1);
    return crc;
}

/* 命令の並び（ビッグエンディアンのバイト列として）の CRC */
static inline uint16_t plc_crc16_prog(const uint16_t *prog, uint16_t n)
{
    uint16_t crc = PLC_CRC_INIT, i;
    for (i = 0; i < n; i++) {
        crc = plc_crc16_update(crc, (uint8_t)(prog[i] >> 8));
        crc = plc_crc16_update(crc, (uint8_t)(prog[i] & 0xFF));
    }
    return crc;
}

/* ヘッダー 8 バイトを作る */
static inline void plc_eep_make_header(uint8_t *h, uint16_t n, uint16_t crc)
{
    h[0] = PLC_EEP_MAGIC0;
    h[1] = PLC_EEP_MAGIC1;
    h[2] = (uint8_t)(n >> 8);
    h[3] = (uint8_t)(n & 0xFF);
    h[4] = (uint8_t)(crc >> 8);
    h[5] = (uint8_t)(crc & 0xFF);
    h[6] = (uint8_t)(~crc >> 8);
    h[7] = (uint8_t)(~crc & 0xFF);
}

#endif /* PLC_EEP_H */
