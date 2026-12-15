#include <zephyr/kernel.h>
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include "deca_device_api.h"
#include "deca_regs.h"
#include "port_platform_zephyr.h"
#include "uwb_protocol.h"

/*
 * 锁规则:
 *  - 工作队列线程里的 dwt_isr()(以及里面调用的 rx_ok_callback)已经持有 DW1000 互斥锁。
 *  - 主线程里每一次访问 DW1000 的 dwt_* 调用都必须自己加锁。
 *  - k_mutex 允许同一线程重复获取,所以嵌套加锁不会死锁。
 *  - 持锁期间不要 printk、不要 sleep。
 */
#define DW_LOCK()    port_platform_zephyr_lock()
#define DW_UNLOCK()  port_platform_zephyr_unlock()

#define THIS_TAG_ID     (NODE_ID_TAG_BASE)
#define ANCHOR_COUNT    3
static const uint8_t anchor_ids[ANCHOR_COUNT] = {
    NODE_ID_ANCHOR_BASE + 0,
    NODE_ID_ANCHOR_BASE + 1,
    NODE_ID_ANCHOR_BASE + 2,
};

#define WAIT_RESPONSE_TIMEOUT_MS  30
#define POLL_INTERVAL_MS          10   /* 两次测距之间的间隔 */

typedef enum { STATE_IDLE, STATE_WAIT_RESPONSE } tag_state_t;

static tag_state_t state = STATE_IDLE;
static uint8_t  current_anchor_idx = 0;
static uint8_t  current_exchange_id = 0;
static int64_t  state_enter_ms = 0;
static uint64_t ta1 = 0;

/* ---- 回调(工作队列线程) -> 主线程 ---- */
K_SEM_DEFINE(rx_sem, 0, 1);
static uint8_t           rx_buf[TWR_FRAME_LEN];
static volatile uint64_t rx_ts;
static dwt_rxdiag_t      rx_diag;       /* 回调里读出,主线程取走(同 rx_buf 的规则) */
static volatile bool     rx_valid;
static volatile uint16_t dbg_last_len;
static volatile uint32_t dbg_err_cnt;

/* 只在回调里调用(此时已持锁) */
static uint64_t read_rx_timestamp_raw(void) {
    uint8_t ts[5];
    uint64_t raw = 0;
    dwt_readrxtimestamp(ts);
    for (int i = 4; i >= 0; i--) raw = (raw << 8) | ts[i];
    return raw;
}

/* 调用者必须已持锁 */
static uint64_t read_tx_timestamp_raw_locked(void) {
    uint8_t ts[5];
    uint64_t raw = 0;
    dwt_readtxtimestamp(ts);
    for (int i = 4; i >= 0; i--) raw = (raw << 8) | ts[i];
    return raw;
}

/* 轮询 TXFRS。每次轮询单独加锁,中间释放,让工作队列线程有机会运行。
 * 延迟发送最长要等回复延迟(约 3 ms)+ 帧时间,所以超时给 10 ms。
 * out_tx_ts 非 NULL 时,在同一次持锁里顺便读出发送时间戳(用于即时发送的 POLL)。 */
static bool wait_tx_done(uint64_t *out_tx_ts) {
    int64_t t0 = k_uptime_get();
    while (k_uptime_get() - t0 <= 10) {
        bool done = false;

        DW_LOCK();
        if (dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS) {
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);
            if (out_tx_ts) *out_tx_ts = read_tx_timestamp_raw_locked();
            done = true;
        }
        DW_UNLOCK();

        if (done) return true;
        k_busy_wait(50);
    }
    return false;
}

static bool send_frame_immediate(const twr_frame_t *frame, uint64_t *out_tx_ts) {
    uint8_t wire[TWR_ON_AIR_FRAME_LEN] = {0};
    twr_frame_pack(frame, wire);

    DW_LOCK();
    dwt_forcetrxoff();
    dwt_writetxdata(TWR_ON_AIR_FRAME_LEN, wire, 0);
    dwt_writetxfctrl(TWR_ON_AIR_FRAME_LEN, 0, 0);
    int ret = dwt_starttx(DWT_START_TX_IMMEDIATE);
    DW_UNLOCK();

    if (ret != DWT_SUCCESS) return false;
    return wait_tx_done(out_tx_ts);
}

static bool send_frame_delayed(const twr_frame_t *frame, uint32_t tx32) {
    uint8_t wire[TWR_ON_AIR_FRAME_LEN] = {0};
    twr_frame_pack(frame, wire);

    DW_LOCK();
    dwt_forcetrxoff();
    dwt_setdelayedtrxtime(tx32);
    dwt_writetxdata(TWR_ON_AIR_FRAME_LEN, wire, 0);
    dwt_writetxfctrl(TWR_ON_AIR_FRAME_LEN, 0, 1);
    int ret = dwt_starttx(DWT_START_TX_DELAYED);
    DW_UNLOCK();

    if (ret != DWT_SUCCESS) return false;
    return wait_tx_done(NULL);
}

static inline void rx_rearm(void) {
    DW_LOCK();
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
    DW_UNLOCK();
}

static inline void next_anchor(void) {
    current_anchor_idx = (current_anchor_idx + 1) % ANCHOR_COUNT;
}

/* 发送 POLL。失败时换下一个 anchor,保持 IDLE,由主循环重试 */
static void start_poll(void) {
    uint8_t anchor_id = anchor_ids[current_anchor_idx];

    twr_frame_t poll = {0};
    poll.frame_type  = FRAME_TYPE_POLL;
    poll.sender_id   = THIS_TAG_ID;
    poll.target_id   = anchor_id;
    poll.exchange_id = current_exchange_id;

    k_sem_reset(&rx_sem);               /* 丢掉旧事件 */

    uint64_t tx_ts;
    if (send_frame_immediate(&poll, &tx_ts)) {
        ta1 = tx_ts;
        state = STATE_WAIT_RESPONSE;
        state_enter_ms = k_uptime_get();
        rx_rearm();
    } else {
        next_anchor();
        k_msleep(1);
    }
}

static void handle_response(const twr_frame_t *resp, uint64_t resp_rx_ts,
                            const dwt_rxdiag_t *diag) {
    if (resp->target_id != THIS_TAG_ID ||
        resp->exchange_id != current_exchange_id ||
        resp->sender_id != anchor_ids[current_anchor_idx]) {
        rx_rearm();                              /* 不是我要的,继续等 */
        return;
    }

    /* ta2 = Tag 自己收到 RESPONSE 的时间戳(Tag 时钟) */
    uint64_t ta2 = resp_rx_ts;

    /* FINAL 的发送时刻 = ta2 + 固定延迟,ta3 提前算好放进帧里 */
    uint32_t tx32 = (uint32_t)((ta2 + RANGING_REPLY_DELAY_UUS * UUS_TO_DWT_TIME) >> 8)
                    & 0xFFFFFFFEUL;
    uint64_t ta3 = ((((uint64_t)tx32) << 8) + ANTENNA_DELAY_VALUE) & TS_MASK;

    twr_frame_t final = {0};
    final.frame_type  = FRAME_TYPE_FINAL;
    final.sender_id   = THIS_TAG_ID;
    final.target_id   = resp->sender_id;
    final.exchange_id = current_exchange_id;
    final.ta1 = ta1;
    final.ta2 = ta2;
    final.ta3 = ta3;

    bool ok = send_frame_delayed(&final, tx32);

    uint8_t anchor_id = anchor_ids[current_anchor_idx];
    uint8_t ex = current_exchange_id;

    next_anchor();
    current_exchange_id++;
    state = STATE_IDLE;

    /* 打印放在发送完成之后 */
    printk("TAG: ex=%u anchor=0x%02x FINAL %s ta1=%llu ta2=%llu ta3=%llu\n",
           ex, anchor_id, ok ? "sent" : "FAILED",
           (unsigned long long)ta1, (unsigned long long)ta2,
           (unsigned long long)ta3);

    /* Tag 收 RESPONSE 时的接收诊断原始值。ta1 是 Tag 发 POLL 的时间戳,
     * 用来和 Anchor 日志里同一次测距对齐(join.py)。r_ 前缀 = Tag 接收。 */
    printk("TDIAG,ex=%u,ta1=%llu,r_f1=%u,r_f2=%u,r_f3=%u,r_c=%u,r_sn=%u,r_fp=%u,r_pac=%u\n",
           ex, (unsigned long long)ta1,
           diag->firstPathAmp1, diag->firstPathAmp2, diag->firstPathAmp3,
           diag->maxGrowthCIR, diag->stdNoise, diag->firstPath, diag->rxPreamCount);

    k_msleep(POLL_INTERVAL_MS);
}

/* ---------------- 回调 ----------------
 * 在工作队列线程里被 dwt_isr() 调用,调用时已持有 DW1000 互斥锁。
 * 这里只读数据、读时间戳、给信号量,不 printk。 */
static void rx_ok_callback(const dwt_cb_data_t *cb) {
    uint16_t len = cb->datalength;      /* 22(含 CRC),兼容 20 */
    dbg_last_len = len;
    rx_valid = false;

    if (len >= TWR_FRAME_LEN && len <= TWR_ON_AIR_FRAME_LEN) {
        dwt_readrxdata(rx_buf, TWR_FRAME_LEN, 0);
        rx_ts = read_rx_timestamp_raw();
        dwt_readdiagnostics(&rx_diag);   /* 必须在下一次 dwt_rxenable 之前读;此时已持锁 */
        rx_valid = true;
    }
    k_sem_give(&rx_sem);
}

static void rx_err_callback(const dwt_cb_data_t *cb) {
    (void)cb;
    dbg_err_cnt++;
    rx_valid = false;
    k_sem_give(&rx_sem);
}

static const dwt_config_t uwb_config = {
    .chan = 5,
    .prf = DWT_PRF_64M,
    .txPreambLength = DWT_PLEN_128,
    .rxPAC = DWT_PAC8,
    .txCode = 9,
    .rxCode = 9,
    .nsSFD = 0,
    .dataRate = DWT_BR_6M8,
    .phrMode = DWT_PHRMODE_STD,
    .sfdTO = (128 + 1 + 8 - 8),
};

int main(void) {
    printk("=== TAG MAIN STARTED ===\n");
    if (port_platform_zephyr_init() != 0) return -1;

    /* 初始化阶段 IRQ 还没打开,工作队列线程不会访问 DW1000,可以不加锁 */
    dwt_initialise(DWT_LOADUCODE);
    printk("DW1000 ID: 0x%08X, ant_dly=%d\n", dwt_readdevid(), ANTENNA_DELAY_VALUE);

    dwt_configure((dwt_config_t *)&uwb_config);
    dwt_settxantennadelay(ANTENNA_DELAY_VALUE);
    dwt_setrxantennadelay(ANTENNA_DELAY_VALUE);

    dwt_setcallbacks(NULL, rx_ok_callback, rx_err_callback, rx_err_callback);
    dwt_setinterrupt(DWT_INT_RFCG | DWT_INT_RPHE | DWT_INT_RFCE |
                     DWT_INT_RFSL | DWT_INT_RFTO | DWT_INT_SFDT, 1);
    port_platform_zephyr_enable_irq();

    uint32_t timeout_cnt = 0;

    while (1) {
        if (state == STATE_IDLE) {
            start_poll();
        }

        if (k_sem_take(&rx_sem, K_MSEC(5)) == 0) {
            if (state != STATE_WAIT_RESPONSE) continue;

            if (!rx_valid) {                       /* 长度错误或接收错误 */
                rx_rearm();
                continue;
            }

            uint64_t ts = rx_ts;
            dwt_rxdiag_t diag = rx_diag;
            twr_frame_t frame;
            if (twr_frame_unpack(rx_buf, &frame) &&
                frame.frame_type == FRAME_TYPE_RESPONSE) {
                handle_response(&frame, ts, &diag);
            } else {
                rx_rearm();
            }
        } else if (state == STATE_WAIT_RESPONSE &&
                   k_uptime_get() - state_enter_ms > WAIT_RESPONSE_TIMEOUT_MS) {
            DW_LOCK();
            dwt_forcetrxoff();
            DW_UNLOCK();

            timeout_cnt++;
            if ((timeout_cnt % 20) == 1) {
                printk("TAG: timeout x%u (anchor 0x%02x) last_len=%u err=%u\n",
                       (unsigned)timeout_cnt, anchor_ids[current_anchor_idx],
                       (unsigned)dbg_last_len, (unsigned)dbg_err_cnt);
            }
            next_anchor();
            state = STATE_IDLE;
        }
    }
    return 0;
}