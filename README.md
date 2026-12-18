# A Tracking System Using UWB

Ultra-wideband (UWB) ranging firmware for the Decawave/Qorvo **DWM1001-DEV** board (DW1000 radio + nRF52832 MCU), running on **Zephyr RTOS**.

One **Tag** measures its distance to three **Anchors** using **asymmetric double-sided two-way ranging (DS-TWR)** with three messages: POLL, RESPONSE and FINAL. Each Anchor computes the distance and prints it together with raw receive diagnostics for offline analysis.

All page numbers below refer to the **DW1000 User Manual, version 2.15** (printed page numbers, "Page N of 244").

---

## Contents

1. [The theory: why UWB](#1-the-theory-why-uwb)
2. [Hardware and radio configuration](#2-hardware-and-radio-configuration)
3. [The main initialization](#3-the-main-initialization)
4. [Threading model](#4-threading-model)
5. [Ranging method: double-sided two-way ranging](#5-ranging-method-double-sided-two-way-ranging)
6. [State machines](#6-state-machines)
7. [Log output](#7-log-output)
8. [Building](#8-building)
9. [Known issues and next steps](#9-known-issues-and-next-steps)
10. [References](#10-references)

---

## 1. The theory: why UWB

### 1.1 Bandwidth and the Shannon–Hartley theorem

The Shannon–Hartley theorem gives the maximum data rate a channel can carry reliably:

```math
C = B \log_2\left(1 + \frac{S}{N}\right)
```

- Wi-Fi and Bluetooth operate over relatively **narrow bandwidths** (1–80 MHz). To carry their data reliably, the **signal-to-noise ratio (S/N)** must be high.
- UWB uses a much **wider bandwidth (B)**: 499.2 MHz on DW1000 channel 5. The same data rate can therefore be carried reliably at a **much lower S/N**.

### 1.2 UWB coexists with Wi-Fi and Bluetooth

![UWB vs. narrowband services](assets/uwb_psd_comparison.jpg)

<p align="center">Figure 1. Power spectral density of UWB and common narrowband services on one scale.</p>

Figure 1 shows how UWB can carry information without disturbing Wi-Fi or Bluetooth.

**UWB does not disturb Wi-Fi or Bluetooth:**

- **Very low power density.** Regulations limit UWB to −41.3 dBm/MHz. Compared with a typical Wi-Fi signal (about 20 dBm over 20 MHz, i.e. about 7 dBm/MHz), this is roughly 48 dB, or about 68,000 times, lower per MHz. It is the same level allowed for unintended emissions from everyday electronics, so to a narrowband receiver UWB looks like a small rise in background noise.
- **Different frequencies.** DW1000 channel 5 (6.24–6.74 GHz) does not overlap Bluetooth (2.4 GHz) or 5 GHz Wi-Fi. Only Wi-Fi 6E shares part of this band.
- **Short transmissions.** UWB transmits only during short ranging exchanges. In this project each frame lasts about 150 µs, so the radio is on air only a few percent of the time.

**UWB still gets its own signal through:**

- **Wide bandwidth.** Total power is P = PSD × B, so spreading the signal over 499.2 MHz gives enough total power even at a very low PSD.
- **Processing gain.** The receiver correlates the known preamble and data pulses, which adds a processing gain of about 10·log₁₀(B/R) (≈ 19 dB for 499.2 MHz and 6.8 Mbps). As a result, the energy per bit (E_b/N₀) stays well above the level needed for reliable detection, even when the S/N per MHz is low.

### 1.3 Why wide bandwidth gives precise ranging

Bandwidth matters for ranging even more than for data. A 499.2 MHz bandwidth corresponds to pulses about **2 ns** wide. Short pulses give:

- **Fine time resolution.** The DW1000 timestamps the arrival of a frame in units of 15.65 ps (p.101). Radio waves travel about 30 cm per nanosecond, so ranging accuracy reaches the 10 cm level (p.6, p.213).
![](assets/accuracy_of_DW1000.jpg)
- **Multipath resolution.** Reflections arrive a few nanoseconds after the direct path and appear as separate peaks in the channel impulse response (CIR). The receiver can pick out the **first path** even when a reflection is stronger (p.32, p.43).
![](assets/P43.jpg)

Narrowband systems such as Bluetooth or Wi-Fi usually estimate distance from signal strength (RSSI), which is affected by obstacles and orientation and is typically accurate only to metres.

> [!NOTE]
> UWB trades power density for bandwidth: it is quiet enough to share the spectrum, yet the receiver recovers the signal through processing gain, and the short pulses allow centimetre-level time-of-flight measurement.

---

## 2. Hardware and radio configuration

| Item | Value |
|---|---|
| Board | DWM1001-DEV (DW1000 + nRF52832) |
| Nodes | 1 Tag, 3 Anchors |
| RTOS | Zephyr |
| UWB driver | Decawave DW1000 driver (`deca_device_api.h`) with a Zephyr port layer (`port_platform_zephyr`) |

Both Tag and Anchor use the same `dwt_config_t`:
```c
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
```
| Parameter | Value | Manual |
|---|---|---|
| Channel | 5 (6489.6 MHz, 499.2 MHz bandwidth) | Table 61, p.218 |
| PRF | 64 MHz | p.218 |
| Preamble code (TX/RX) | 9 | Table 61, p.218 |
| Preamble length | 128 symbols | Table 57, p.209 |
| PAC size | 8 | Table 6, p.31 |
| Data rate | 6.8 Mbps | p.209 |
| SFD | Standard | p.32 |
| PHR mode | Standard (frames up to 127 bytes) | p.30 |
| SFD timeout | 128 + 1 + 8 − 8 = 129 symbols | p.32, p.147 |

---

## 3. The main initialization

The initialization code in `main()` is mapped onto **Figure 9 (p.17)** of the DW1000 User Manual. The coloured regions show which chip state each initialization step runs in: hardware reset during POWERON/WAKEUP, software init in INIT, and configuration in IDLE.

![Initialization mapped to DW1000 Figure 9](assets/The_main_initialization.jpg)

```c
int main(void) {
    if (port_platform_zephyr_init() != 0) return -1;
    dwt_initialise(DWT_LOADUCODE);
    dwt_configure((dwt_config_t *)&uwb_config);
    dwt_settxantennadelay(ANTENNA_DELAY_VALUE);
    dwt_setrxantennadelay(ANTENNA_DELAY_VALUE);
    dwt_setcallbacks(NULL, rx_ok_callback, rx_err_callback, rx_err_callback);
    dwt_setinterrupt(DWT_INT_RFCG | DWT_INT_RPHE | DWT_INT_RFCE |
                     DWT_INT_RFSL | DWT_INT_RFTO | DWT_INT_SFDT, 1);
    port_platform_zephyr_enable_irq();
    /* ... main loop ... */
}
```

| Step | Chip state | What it does | Manual |
|---|---|---|---|
| `port_platform_zephyr_init()` | POWERON → WAKEUP | Configure GPIO and SPI (≤ 3 MHz), reset the DW1000 via the RSTn pin, wait until it wakes up | p.9, p.17 |
| `dwt_initialise()` | INIT (XTI clock) | Verify the device ID (`0xDECA0130`), soft-reset the chip, apply OTP calibration (LDO tune, crystal trim), load the LDE microcode. SPI must stay ≤ 3 MHz until it returns | p.19, p.23, p.65, p.195, p.201 |
| `dwt_configure()` | IDLE | Channel, PRF, preamble code, PAC, SFD timeout, PLL/RF and receiver tuning | p.22–23, p.218 |
| Antenna delays | IDLE | TX delay (0x18) and RX delay (0x2E:1804), applied later to every timestamp | p.25, p.33, p.206 |
| `dwt_setcallbacks()` | IDLE | Register RX callbacks (MCU side only, no SPI access) | — |
| `dwt_setinterrupt()` | IDLE | Unmask RX events in SYS_MASK (0x0E) so they drive the IRQ pin | p.13, p.82 |
| `port_platform_zephyr_enable_irq()` | IDLE | Enable the MCU interrupt. **From here on, every DW1000 access must hold the lock** | — |

The order matters: antenna delays must be set before the first TX/RX, callbacks must be registered before interrupts are enabled, and the MCU interrupt is enabled last.

---

## 4. Threading model

```
┌─ Main thread: state machine ──┐        ┌─ Work queue thread ───────────┐
│ build and send frames         │        │ IRQ → dwt_isr() (lock held)   │
│ compute delayed TX times      │        │   RXFCG → rx_ok_callback      │
│ handle received frames        │ ←sem── │     read data, timestamp,     │
│ print logs                    │        │     diagnostics               │
└───────────────────────────────┘        │   error → rxreset → err_cb    │
                                         │     → k_sem_give              │
                                         └───────────────────────────────┘
```

1. The DW1000 raises its IRQ pin; the GPIO ISR submits work to a Zephyr work queue.
2. The work queue thread takes the DW1000 mutex and calls `dwt_isr()`, which dispatches to the registered callback.
3. The callback copies the frame, the RX timestamp and the diagnostics, then signals the main thread with `k_sem_give()`.
4. The main thread parses the frame and decides what to send next.

**Locking rules**

- `dwt_isr()` and the callbacks it calls run with the DW1000 mutex already held.
- Every DW1000 access from the main thread must take the lock (`DW_LOCK()` / `DW_UNLOCK()`).
- `k_mutex` is recursive, so nested locking in the same thread does not deadlock.
- Do not `printk()` or sleep while holding the lock.

**Why the RX timestamp and diagnostics are read in the callback**: they must be read before the receiver is re-enabled, otherwise the next frame overwrites them (p.33, p.43). After any RX error or timeout, the driver's `dwt_isr()` calls `dwt_rxreset()` before the error callback, as required by p.33.

---

## 5. Ranging method: double-sided two-way ranging

### 5.1 Single-sided two-way ranging and its problem

In **single-sided two-way ranging (SS-TWR)**, the Tag sends a message, the Anchor replies after a known delay, and the Tag measures the round trip (p.225):

```
T_prop = (T_round − T_reply) / 2
```

`T_round` is measured with the Tag's clock and `T_reply` with the Anchor's clock. Every crystal is slightly off its nominal frequency (up to ±20 ppm), so the error grows with the reply time:

```
error ≈ ½ × (e_B − e_A) × T_reply
```

With the settings used here (6.8 Mbps, 128-symbol preamble) the reply time is about 275 µs. A 20 ppm clock difference then gives about 2.8 ns, or **about 84 cm** of ranging error (Table 66, p.226).

### 5.2 Double-sided two-way ranging

**DS-TWR** adds a second round trip in the opposite direction, so that the clock errors of the two devices cancel. Using the reply of the first round trip as the start of the second one needs only **three messages** (p.227):

![DS-TWR message sequence](assets/ds_twr_sequence.jpg)

| Timestamp | Taken by | Event | How it is obtained |
|---|---|---|---|
| `ta1` | Tag | POLL sent | TX_STAMP (0x17) after TXFRS, p.25, p.103 |
| `tb1` | Anchor | POLL received | RX_STAMP (0x15) in the RX callback, p.33, p.101 |
| `tb2` | Anchor | RESPONSE sent | Pre-computed for delayed TX |
| `ta2` | Tag | RESPONSE received | RX_STAMP in the RX callback |
| `ta3` | Tag | FINAL sent | Pre-computed for delayed TX, sent inside FINAL |
| `tb3` | Anchor | FINAL received | RX_STAMP in the RX callback |

### 5.3 Distance calculation (on the Anchor)

```
Ra1 = ta2 − ta1      (Tag round trip)       Da1 = tb2 − tb1   (Anchor reply)
Ra2 = tb3 − tb2      (Anchor round trip)    Da2 = ta3 − ta2   (Tag reply)

ToF = (Ra1 × Ra2 − Da1 × Da2) / (Ra1 + Ra2 + Da1 + Da2)
distance = ToF × DWT_TIME_UNITS × SPEED_OF_LIGHT
```

With ideal clocks, substituting `Ra1 = Da1 + 2·ToF` and `Ra2 = Da2 + 2·ToF` gives exactly `ToF`, so the formula is exact rather than approximate. With real clocks the remaining error is

```
error = ToF × (1 − (k_a + k_b) / 2)
```

which scales with the **time of flight itself** (nanoseconds), not with the reply time (hundreds of microseconds). Even at 100 m with 40 ppm total clock offset this is only about 2.2 mm (p.228). The reply times on the two sides **do not need to be equal**, which is why this scheme is called *asymmetric*.

Implementation details:

- Timestamp differences are taken modulo 2⁴⁰ (`TS_MASK`), so counter wrap-around (~17.2 s) is handled.
- The calculation uses `double` to keep precision in the large products.

### 5.4 Delayed transmission

RESPONSE and FINAL are sent with **delayed TX** (p.25–26), so the sender knows its transmit timestamp before the frame leaves and can put it into the message:

```c
uint32_t tx32 = (uint32_t)((rx_ts + RANGING_REPLY_DELAY_UUS * UUS_TO_DWT_TIME) >> 8) & 0xFFFFFFFEUL;
uint64_t tx_ts = ((((uint64_t)tx32) << 8) + ANTENNA_DELAY_VALUE) & TS_MASK;
```

- `>> 8` and `& 0xFFFFFFFE` together clear the low 9 bits, which the DW1000 ignores in the delayed TX time (8 ns resolution).
- The programmed time is the raw RMARKER time, so the TX antenna delay is added to get the real timestamp.
- If the host is too late, the driver detects HPDWARN, cancels the transmission and returns an error (p.26).

### 5.5 Remaining error sources

Once clock error is removed, accuracy depends on how precisely each arrival time is measured:

- **First-path detection**: under non-line-of-sight conditions the direct path is weak and the measured distance becomes longer (p.43–45).
- **Antenna delay calibration**: 1 ns of antenna delay error gives about 15 cm of ranging error (p.206).
- **Range bias with received power** (APS011) and **temperature drift** of about 2.15 mm/°C (p.208).

---

## 6. State machines

### Tag

```
STATE_IDLE
  └─ start_poll(): send POLL (immediate TX) → read ta1 → enable RX
STATE_WAIT_RESPONSE
  ├─ RESPONSE from the expected Anchor (target, sender and exchange_id match)
  │    → compute ta3 → send FINAL (delayed TX, carries ta1, ta2, ta3)
  │    → next Anchor, exchange_id++ → STATE_IDLE
  ├─ wrong frame or RX error → re-enable RX, keep waiting
  └─ no RESPONSE within WAIT_RESPONSE_TIMEOUT_MS (30 ms)
       → force TRX off → next Anchor → STATE_IDLE
```

The Tag cycles through the three Anchors, one exchange at a time, with `POLL_INTERVAL_MS` (10 ms) between exchanges.

### Anchor

```
A_IDLE (receiver always on)
  └─ POLL addressed to this Anchor
       → handle_poll(): save tb1 → compute tb2 → send RESPONSE (delayed TX) → enable RX
A_WAIT_FINAL
  ├─ FINAL from the same Tag with the same exchange_id
  │    → handle_final(): tb3 → compute distance → enable RX → print → A_IDLE
  └─ anything else → re-enable RX
```

---

## 7. Log output

**Anchor**

```
RANGE,anchor=0x..,tag=0x..,ex=<id>,dist_mm=<mm>
DIAG,ex=<id>,dist_mm=<mm>,p_f1=..,p_f2=..,p_f3=..,p_c=..,p_sn=..,p_fp=..,p_pac=..,f_f1=..,...
  ts: ta1=.. ta2=.. ta3=.. tb1=.. tb2=.. tb3=..
```

**Tag**

```
TAG: ex=<id> anchor=0x.. FINAL sent ta1=.. ta2=.. ta3=..
TDIAG,ex=<id>,ta1=..,r_f1=..,r_f2=..,r_f3=..,r_c=..,r_sn=..,r_fp=..,r_pac=..
```

Diagnostic field prefixes: `p_` = Anchor receiving POLL, `f_` = Anchor receiving FINAL, `r_` = Tag receiving RESPONSE.

| Field | Register value | Manual |
|---|---|---|
| `f1`, `f2`, `f3` | FP_AMPL1/2/3, first-path amplitudes | p.43–45 |
| `c` | CIR_PWR | p.97 |
| `sn` | STD_NOISE | p.97 |
| `fp` | FP_INDEX (10.6 fixed point) | p.101 |
| `pac` | RXPACC, raw preamble accumulation count | p.93 |

Raw values are logged so that first-path power, receive power and their difference (LOS/NLOS indicator, p.44–45) can be computed on the PC (`diag.py`) instead of in firmware. Tag and Anchor logs are joined on `ta1` (`join.py`).

---

## 8. Building

The Tag and the Anchors are separate applications. Each Anchor board is built with its own index, which sets its node ID:

```c
#define THIS_ANCHOR_ID (NODE_ID_ANCHOR_BASE + ANCHOR_NODE_INDEX)   /* 0, 1 or 2 */
```

Example (adapt to your project layout and CMake setup):

```sh
# Tag
west build -b decawave_dwm1001_dev tag

# Anchors 0, 1 and 2
west build -b decawave_dwm1001_dev anchor -- -DEXTRA_CFLAGS="-DANCHOR_NODE_INDEX=0"
west build -b decawave_dwm1001_dev anchor -- -DEXTRA_CFLAGS="-DANCHOR_NODE_INDEX=1"
west build -b decawave_dwm1001_dev anchor -- -DEXTRA_CFLAGS="-DANCHOR_NODE_INDEX=2"
```

Shared constants (`NODE_ID_*`, `RANGING_REPLY_DELAY_UUS`, `ANTENNA_DELAY_VALUE`, `TS_MASK`, frame lengths, etc.) live in `uwb_protocol.h`.

---

## 9. Known issues and next steps

- **Range**: in the current setup, ranging becomes unreliable beyond about 3–3.5 m. The radio configuration supports tens of metres (p.209), so this is still being investigated.
- **TX spectrum not configured**: `dwt_configuretxrf()` is not called, so TX_POWER and TC_PGDELAY keep their reset values. The manual states that the default TC_PGDELAY (0xC5) is incorrect for channel 5 and recommends 0xC0, with TX_POWER 0x25456585 for channel 5 / 64 MHz PRF (p.22–23, p.110, p.159).
- **Return value of `dwt_initialise()` is not checked**: an SPI failure would go unnoticed.
- **Response timeout**: the Tag relies on a 30 ms software timeout while the reply delay is about 3 ms. A shorter timeout or a DW1000 preamble detection timeout (p.32, p.147) would recover faster from a missing Anchor.
- **RX after TX**: the receiver is re-enabled by the host after polling TXFRS. Using `DWT_RESPONSE_EXPECTED` with `dwt_setrxaftertxdelay()` (p.53) would make the turnaround deterministic.
- **Message count**: each Anchor needs its own 3-message exchange (9 messages per round). A broadcast POLL with staggered RESPONSEs and one broadcast FINAL needs only 5 messages for 3 Anchors (p.229–230).
- **POLL ranging bit**: POLL is sent with the PHR ranging bit cleared, FINAL and RESPONSE with it set (p.73, p.217). Harmless, but could be made consistent.

---

## 10. References

- DW1000 User Manual, version 2.15, Decawave 2017
- APS011: Sources of error in DW1000 based two-way ranging schemes
- APS014: Antenna delay calibration of DW1000-based products and systems
- APS006 Part 3: DW1000 metrics for estimation of non line of sight operating conditions
- IEEE 802.15.4-2011