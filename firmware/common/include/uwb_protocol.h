#ifndef UWB_PROTOCOL_H
#define UWB_PROTOCOL_H

#include <stdint.h>
#include <string.h>

#define NODE_ID_ANCHOR_BASE  0x10
#define NODE_ID_TAG_BASE     0x20

#define FRAME_TYPE_POLL      1
#define FRAME_TYPE_RESPONSE  2
#define FRAME_TYPE_FINAL     3

#define TWR_FRAME_LEN        20
#define DW1000_AUTO_CRC_LEN  2
#define TWR_ON_AIR_FRAME_LEN (TWR_FRAME_LEN + DW1000_AUTO_CRC_LEN)

/* POLL->RESPONSE 以及 RESPONSE->FINAL 的固定回复延迟,单位 UWB 微秒 (uus) */
#define RANGING_REPLY_DELAY_UUS  3000
/* 天线延迟,TX/RX 共用同一个值,需要校准 */
#define ANTENNA_DELAY_VALUE      16445     /* 16467->16476->16445 */

/* 时间单位 */
#ifndef UUS_TO_DWT_TIME
#define UUS_TO_DWT_TIME   65536ULL            /* 1 uus = 65536 个 DW1000 时间单位 */
#endif
#ifndef DWT_TIME_UNITS
#define DWT_TIME_UNITS    (1.0 / 499.2e6 / 128.0)
#endif
#define SPEED_OF_LIGHT    299792458.0
#define TS_MASK           ((1ULL << 40) - 1)

typedef struct {
    uint8_t  frame_type;
    uint8_t  sender_id;
    uint8_t  target_id;
    uint8_t  exchange_id;
    uint64_t ta1;
    uint64_t ta2;
    uint64_t ta3;
    uint8_t  checksum;
} twr_frame_t;

static inline uint8_t calc_checksum(const uint8_t *data, int len) {
    uint8_t sum = 0;
    for (int i = 0; i < len; i++) sum += data[i];
    return sum;
}

/* buf 至少 TWR_FRAME_LEN 字节 */
static inline void twr_frame_pack(const twr_frame_t *f, uint8_t *buf) {
    memset(buf, 0, TWR_FRAME_LEN);
    buf[0] = f->frame_type;
    buf[1] = f->sender_id;
    buf[2] = f->target_id;
    buf[3] = f->exchange_id;

    /* ta1, ta2, ta3 各 5 字节(低字节在前) */
    for (int i = 0; i < 5; i++) {
        buf[4 + i]  = (f->ta1 >> (i * 8)) & 0xFF;
        buf[9 + i]  = (f->ta2 >> (i * 8)) & 0xFF;
        buf[14 + i] = (f->ta3 >> (i * 8)) & 0xFF;
    }
    buf[TWR_FRAME_LEN - 1] = calc_checksum(buf, TWR_FRAME_LEN - 1);
}

static inline int twr_frame_unpack(const uint8_t *buf, twr_frame_t *f) {
    if (calc_checksum(buf, TWR_FRAME_LEN - 1) != buf[TWR_FRAME_LEN - 1]) return 0;

    /* 全 0 数据校验和也是 0,必须额外检查帧类型 */
    if (buf[0] < FRAME_TYPE_POLL || buf[0] > FRAME_TYPE_FINAL) return 0;

    f->frame_type  = buf[0];
    f->sender_id   = buf[1];
    f->target_id   = buf[2];
    f->exchange_id = buf[3];

    f->ta1 = f->ta2 = f->ta3 = 0;
    for (int i = 0; i < 5; i++) {
        f->ta1 |= ((uint64_t)buf[4 + i])  << (i * 8);
        f->ta2 |= ((uint64_t)buf[9 + i])  << (i * 8);
        f->ta3 |= ((uint64_t)buf[14 + i]) << (i * 8);
    }
    f->checksum = buf[TWR_FRAME_LEN - 1];
    return 1;
}

#endif
