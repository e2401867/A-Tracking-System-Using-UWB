# A tracking System by using UWB

## The thery 

1. **Why Ultra Wideband is better than Bluetooth or Wi-fi in real-time communicaiton**

Based on `Shannon–Hartley theorem`, as long as the channel capacity meets the data rate in the formula below, message can be transmitted reliably.
```math
C = B \log_2(1 + S/N)
```
- Usually, in our daily life, we use wifi and bluetooth a lot, which operate over relatively narrow bandwidth. In this case, the `signal to noise ratio(S/N)` must high enough for the message to be received reliably
- Compared with Wi-Fi and bluetooth, UWB use a wider bandwidth`(B)`, allowing reliable communication even under a lower `S/N`.

![UWB vs. narrowband services](assets/uwb_psd_comparison.jpg)

<p align="center">Figure 1. Power spectral density of UWB and common narrowband services on one scale.</p>


Figure 1 shows how UWB can carry information without disturbing Wi-Fi or Bluetooth.

**UWB does not disturb Wi-Fi or Bluetooth:**

- **Very low power density.** The FCC limits UWB to −41.3 dBm/MHz. This is about 48 dB, or roughly 68,000 times, below the power per MHz of a typical Wi-Fi signal, and is similar to the stray emissions allowed for everyday electronics. To a narrowband receiver, UWB looks like a small rise in background noise.
- **Different frequencies.** DW1000 Channel 5 (6.24–6.74 GHz) does not overlap Bluetooth (2.4 GHz) or 5 GHz Wi-Fi. Only Wi-Fi 6E shares this band.
- **Short transmissions.** In a ranging system, UWB transmits only during short ranging exchanges, typically less than 1% of the time.

**UWB still gets its own signal through:**

- **Wide bandwidth.** Total power is P = PSD × B, so spreading the signal over 499.2 MHz gives enough total power even at a very low PSD.
- **Processing gain.** The receiver correlates the known preamble and data pulses, which adds a processing gain of 10·log₁₀(B/R). As a result, the energy per bit (E_b/N₀) stays well above the level needed for reliable detection, even when the S/N per MHz is low.


```C
static bool wait_tx_done(void) {

int64_t t0 = k_uptime_get();

while (k_uptime_get() - t0 <= 10) {

bool done = false;

}
```




> [!NOTE]
> FOR TESTRING NOTE 
> UWB trades power density for bandwidth: it is quiet enough to share the spectrum, yet the receiver recovers the signal through processing gain.


1. **The main initialization**
Based on Figure 9 (p.17) of the DW1000 User Manual. The coloured regions show which chip state each initialization step in main() runs in: hardware reset during POWERON/WAKEUP, software init in INIT, and configuration in IDLE.

![UWB vs. narrowband services](assets/The_main_initialization.jpg)
```C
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
    //... 
}
```


















