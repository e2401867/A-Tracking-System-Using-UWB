#include <zephyr/kernel.h>
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include "deca_device_api.h"
#include "deca_regs.h"
#include "port_platform_zephyr.h"
#include "uwb_protocol.h"

#ifndef ANCHOR_NODE_INDEX
#define ANCHOR_NODE_INDEX 0   /* 三块板分别用 -DANCHOR_NODE_INDEX=0/1/2 编译 */
#endif
#define THIS_ANCHOR_ID (NODE_ID_ANCHOR_BASE + ANCHOR_NODE_INDEX)

/*
 * 锁规则:
 *  - 工作队列线程里的 dwt_isr()(以及里面调用的 rx_ok_callback)已经持有 DW1000 互斥锁。
 *  - 主线程里每一次访问 DW1000 的 dwt_* 调用都必须自己加锁。
 *  - k_mutex 允许同一线程重复获取,所以嵌套加锁不会死锁。
 *  - 持锁期间不要 printk、不要 sleep。
 */
#define DW_LOCK()    port_platform_zephyr_lock()
#define DW_UNLOCK()  port_platform_zephyr_unlock()

typedef enum { A_IDLE, A_WAIT_FINAL } anchor_state_t;

static anchor_state_t a_state = A_IDLE;
static uint64_t tb1, tb2;
static uint8_t  cur_tag_id, cur_exchange_id;
static dwt_rxdiag_t poll_diag;          /* 收到 POLL 时的接收诊断 */

/* ---- 回调(工作队列线程) -> 主线程 的数据 ---- */
K_SEM_DEFINE(rx_sem, 0, 1);
static uint8_t           rx_buf[TWR_FRAME_LEN];
static volatile uint64_t rx_ts;
static dwt_rxdiag_t      rx_diag;       /* 回调里读出,主线程取走(同 rx_buf 的规则) */
static volatile bool     rx_valid;
static volatile uint16_t dbg_last_len;
static volatile uint32_t dbg_err_cnt;

/* ---------------- 时间戳工具 ---------------- */
/* 只在回调里调用(此时已持锁) */
static uint64_t read_rx_timestamp_raw(void) {
    uint8_t ts[5];
    uint64_t raw = 0;
    dwt_readrxtimestamp(ts);
    for (int i = 4; i >= 0; i--) raw = (raw << 8) | ts[i];
    return raw;
}

/* 40 bit 回绕安全的差值 */
static int64_t ts_diff(uint64_t later, uint64_t earlier) {
    return (int64_t)((later - earlier) & TS_MASK);
}

/* 标准 DS-TWR:
 *   Ra1 = ta2-ta1, Da1 = tb2-tb1, Ra2 = tb3-tb2, Da2 = ta3-ta2
 *   ToF = (Ra1*Ra2 - Da1*Da2) / (Ra1+Ra2+Da1+Da2)
 */
static double compute_distance_m(uint64_t tb1, uint64_t tb2, uint64_t tb3,
                                 uint64_t ta1, uint64_t ta2, uint64_t ta3) {
    double ra1 = (double)ts_diff(ta2, ta1);
    double da1 = (double)ts_diff(tb2, tb1);
    double ra2 = (double)ts_diff(tb3, tb2);
    double da2 = (double)ts_diff(ta3, ta2);

    double tof = (ra1 * ra2 - da1 * da2) / (ra1 + ra2 + da1 + da2);
    return tof * DWT_TIME_UNITS * SPEED_OF_LIGHT;
}

/* ---------------- 收发 ---------------- */

/* 轮询 TXFRS。每次轮询单独加锁,中间释放,让工作队列线程有机会运行。
 * 延迟发送最长要等回复延迟(约 3 ms)+ 帧时间,所以超时给 10 ms。 */
static bool wait_tx_done(void) {
    int64_t t0 = k_uptime_get();
    while (k_uptime_get() - t0 <= 10) {
        bool done = false;

        DW_LOCK();
        if (dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS) {
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS);
            done = true;
        }
        DW_UNLOCK();

        if (done) return true;
        k_busy_wait(50);
    }
    return false;
}

/* tx32 = 40 位发送时间的高 32 位(最低位已清零) */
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

    if (ret != DWT_SUCCESS) return false;   /* 延迟已过(HPDWARN),放弃本次测距 */
    return wait_tx_done();
}

static inline void rx_rearm(void) {
    DW_LOCK();
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
    DW_UNLOCK();
}

/* ---------------- 业务处理 ---------------- */
static void handle_poll(const twr_frame_t *poll, uint64_t poll_rx_ts,
                        const dwt_rxdiag_t *diag) {
    poll_diag = *diag;
    tb1 = poll_rx_ts;
    cur_tag_id = poll->sender_id;
    cur_exchange_id = poll->exchange_id;

    /* 以 POLL 接收时间为基准定时发送 RESPONSE(不要用 systime) */
    uint32_t tx32 = (uint32_t)((tb1 + RANGING_REPLY_DELAY_UUS * UUS_TO_DWT_TIME) >> 8)
                    & 0xFFFFFFFEUL;
    tb2 = ((((uint64_t)tx32) << 8) + ANTENNA_DELAY_VALUE) & TS_MASK;

    twr_frame_t resp = {0};
    resp.frame_type  = FRAME_TYPE_RESPONSE;
    resp.sender_id   = THIS_ANCHOR_ID;
    resp.target_id   = cur_tag_id;
    resp.exchange_id = cur_exchange_id;

    if (send_frame_delayed(&resp, tx32)) {
        a_state = A_WAIT_FINAL;
        rx_rearm();                       /* 立刻进入接收,等 FINAL */
        printk("ANCHOR: POLL ex=%u -> RESPONSE sent\n", cur_exchange_id);
    } else {
        a_state = A_IDLE;
        rx_rearm();
        printk("ANCHOR: delayed TX failed (delay too short?)\n");
    }
}

static void handle_final(const twr_frame_t *final, uint64_t final_rx_ts,
                         const dwt_rxdiag_t *diag) {
    if (a_state != A_WAIT_FINAL ||
        final->sender_id != cur_tag_id ||
        final->exchange_id != cur_exchange_id) {
        rx_rearm();
        return;
    }
    a_state = A_IDLE;

    uint64_t tb3 = final_rx_ts;
    double dist = compute_distance_m(tb1, tb2, tb3,
                                     final->ta1, final->ta2, final->ta3);
    rx_rearm();   /* 先重新开接收,再打印 */

    printk("RANGE,anchor=0x%02x,tag=0x%02x,ex=%u,dist_mm=%d\n",
           THIS_ANCHOR_ID, cur_tag_id, cur_exchange_id, (int)(dist * 1000.0));
    /* 接收诊断原始值(F1/F2/F3=首径幅度, c=CIR_PWR, sn=STD_NOISE, fp=首径索引 10.6 定点,
     * pac=RXPACC 原始计数)。dB 差值在电脑上用 diag.py 算,固件里不依赖 libm。
     * p_ = 收到 POLL(Tag->Anchor),f_ = 收到 FINAL(Tag->Anchor)。 */
    printk("DIAG,ex=%u,dist_mm=%d,"
           "p_f1=%u,p_f2=%u,p_f3=%u,p_c=%u,p_sn=%u,p_fp=%u,p_pac=%u,"
           "f_f1=%u,f_f2=%u,f_f3=%u,f_c=%u,f_sn=%u,f_fp=%u,f_pac=%u\n",
           cur_exchange_id, (int)(dist * 1000.0),
           poll_diag.firstPathAmp1, poll_diag.firstPathAmp2, poll_diag.firstPathAmp3,
           poll_diag.maxGrowthCIR, poll_diag.stdNoise, poll_diag.firstPath, poll_diag.rxPreamCount,
           diag->firstPathAmp1, diag->firstPathAmp2, diag->firstPathAmp3,
           diag->maxGrowthCIR, diag->stdNoise, diag->firstPath, diag->rxPreamCount);
    printk("  ts: ta1=%llu ta2=%llu ta3=%llu tb1=%llu tb2=%llu tb3=%llu\n",
           (unsigned long long)final->ta1, (unsigned long long)final->ta2,
           (unsigned long long)final->ta3, (unsigned long long)tb1,
           (unsigned long long)tb2, (unsigned long long)tb3);
}

/* ---------------- 回调 ----------------
 * 在工作队列线程里被 dwt_isr() 调用,调用时已持有 DW1000 互斥锁。
 * 这里只读数据、读时间戳、给信号量,不 printk。 */
static void rx_ok_callback(const dwt_cb_data_t *cb) {
    uint16_t len = cb->datalength;      /* 通常是 22 (含 2 字节 CRC),也兼容 20 */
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
    k_sem_give(&rx_sem);               /* 交给主线程重新开接收 */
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
    if (port_platform_zephyr_init() != 0) {
        printk("port_platform_zephyr_init failed\n");
        return -1;
    }

    /* 初始化阶段 IRQ 还没打开,工作队列线程不会访问 DW1000,可以不加锁 */
    dwt_initialise(DWT_LOADUCODE);
    printk("DW1000 ID: 0x%08X\n", dwt_readdevid());

    dwt_configure((dwt_config_t *)&uwb_config);
    dwt_settxantennadelay(ANTENNA_DELAY_VALUE);
    dwt_setrxantennadelay(ANTENNA_DELAY_VALUE);

    /* 好帧 + 各类错误都开中断,错误时由主线程重新开 RX */
    dwt_setcallbacks(NULL, rx_ok_callback, rx_err_callback, rx_err_callback);
    dwt_setinterrupt(DWT_INT_RFCG | DWT_INT_RPHE | DWT_INT_RFCE |
                     DWT_INT_RFSL | DWT_INT_RFTO | DWT_INT_SFDT, 1);
    port_platform_zephyr_enable_irq();
    rx_rearm();

    printk("Anchor 0x%02x started (DS-TWR), ant_dly=%d\n",
           THIS_ANCHOR_ID, ANTENNA_DELAY_VALUE);

    while (1) {
        /* 1 秒无事件时打印一次状态,方便确认是否有中断进来 */
        if (k_sem_take(&rx_sem, K_SECONDS(1)) != 0) {
            printk("ANCHOR: idle, last_len=%u err=%u\n",
                   (unsigned)dbg_last_len, (unsigned)dbg_err_cnt);
            continue;
        }

        if (!rx_valid) {                 /* 长度不对或接收错误 */
            rx_rearm();
            continue;
        }

        uint64_t ts = rx_ts;             /* 先拷贝,避免被后续事件覆盖 */
        dwt_rxdiag_t diag = rx_diag;
        twr_frame_t frame;
        if (!twr_frame_unpack(rx_buf, &frame)) {
            rx_rearm();
            continue;
        }

        /* 只处理发给自己的帧 */
        if (frame.target_id != THIS_ANCHOR_ID) {
            rx_rearm();
            continue;
        }

        if (frame.frame_type == FRAME_TYPE_POLL) {
            handle_poll(&frame, ts, &diag);
        } else if (frame.frame_type == FRAME_TYPE_FINAL) {
            handle_final(&frame, ts, &diag);
        } else {
            rx_rearm();
        }
    }
    return 0;
}