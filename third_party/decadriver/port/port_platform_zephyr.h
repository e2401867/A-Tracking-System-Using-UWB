/*
 * port_platform_zephyr.h —— DW1000驱动的Zephyr移植层
 *
 * 背景(重要,别跳过):
 * Decawave官方dwm1001-examples仓库里的deca_driver/port/port_platform.c
 * 是直接写死在Nordic nRF5 SDK上的(#include了nrf_drv_spi.h、nrf_gpio.h
 * 这些nRF5 SDK专属头文件),不能直接拿到Zephyr工程里用。
 *
 * 好消息是:真正的驱动逻辑deca_device.c本身并不依赖nRF5 SDK,它只通过
 * 几个抽象函数(readfromspi/writetospi/deca_sleep/decamutexon/decamutexoff
 * 等)访问硬件——这几个函数的"接口形状"是deca_device.c定死的,但"内部怎么
 * 实现"是可以换掉的。这份文件就是把这几个函数,用Zephyr自己的SPI/GPIO API
 * 重新实现一遍,函数名和参数完全对齐官方接口,deca_device.c不用改一行。
 *
 * 你需要做的:在你的板级devicetree overlay里,按照
 * anchor_firmware/boards/dwm1001_dw1000.overlay.template这份模板,
 * 定义好zephyr,user节点里的两个GPIO属性,以及SPI设备子节点。
 */

#ifndef PORT_PLATFORM_ZEPHYR_H_
#define PORT_PLATFORM_ZEPHYR_H_

#include <stdint.h>
#include "deca_types.h"
#include "deca_device_api.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 默认天线延迟值,和官方示例保持一致,实际项目要自己标定 */
#define TX_ANT_DLY 16456
#define RX_ANT_DLY 16456

/* ---- deca_device.c需要调用的接口,函数名/参数必须和官方一致 ---- */
int readfromspi(uint16 headerLength, const uint8 *headerBuffer,
                 uint32 readlength, uint8 *readBuffer);
int writetospi(uint16 headerLength, const uint8 *headerBuffer,
               uint32 bodylength, const uint8 *bodyBuffer);
decaIrqStatus_t decamutexon(void);
void decamutexoff(decaIrqStatus_t s);

void deca_sleep(unsigned int time_ms);

void setup_DW1000RSTnIRQ(int enable);
void reset_DW1000(void);

void port_wakeup_dw1000(void);
void port_wakeup_dw1000_fast(void);

void port_set_dw1000_slowrate(void);
void port_set_dw1000_fastrate(void);

/* Zephyr专属:初始化SPI/GPIO设备句柄,主程序main()一开始要调用这个,
 * 官方nRF5版本没有这一步(它靠SDK自己的板级初始化代码完成),
 * Zephyr的做法是每个驱动模块自己拿设备句柄,所以单独加了这个初始化函数。
 * 注意:这一步只做资源获取和回调注册,不会打开物理中断——物理中断
 * 要等DW1000真正配置好(dwt_initialise+dwt_configure+dwt_setinterrupt
 * 都跑完)之后,显式调用port_platform_zephyr_enable_irq()才会打开,
 * 避免在芯片还没准备好之前误触发中断,把中断状态搞乱。 */
int port_platform_zephyr_init(void);

/* 在dwt_setinterrupt()之后调用,真正打开物理中断触发 */
int port_platform_zephyr_enable_irq(void);

/* 真正的跨线程互斥锁——应用层任何自己发起的SPI相关操作(比如
 * Anchor 0周期性发SYNC帧)在真正调用dwt_writetxdata/dwt_starttx这些
 * 函数之前,都要先lock、结束后unlock,确保不会和"处理收到的数据"
 * 那个工作队列线程同时摸SPI总线。 */
void port_platform_zephyr_lock(void);
void port_platform_zephyr_unlock(void);

#ifdef __cplusplus
}
#endif

#endif /* PORT_PLATFORM_ZEPHYR_H_ */
