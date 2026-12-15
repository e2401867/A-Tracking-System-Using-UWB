/*
 * port_platform_zephyr.c
 *
 * 实现方式核对说明(不是凭空写的,对照过官方仓库两处真实代码):
 * 1. deca_driver/port/port_platform.c(nRF5版) —— 确认了reset_DW1000()的
 *    具体时序(先配置成输出拉低、延时、再配置成输入让外部上拉拉回高电平)
 *    和SPI慢速/快速两档切换的逻辑,这里原样保留同样的时序,只是换成用
 *    Zephyr的GPIO/SPI API实现。
 * 2. examples/ss_twr_init_int/main.c —— 确认了真实的中断驱动收发模式:
 *    DW1000的IRQ引脚上升沿触发一个中断处理函数,这个函数唯一要做的事
 *    就是调用驱动内部的dwt_isr()(由dwt_isr()自己去判断状态、调用你在
 *    dwt_setcallbacks()里注册的rx_ok_cb等回调)。这份代码里的GPIO中断
 *    回调完全照这个模式实现。
 *
 * 你需要在板级devicetree overlay里定义:
 *   - 一个"zephyr,user"节点,带dw1000-rst-gpios和dw1000-irq-gpios两个属性
 *   - 一个挂在SPI总线下、节点label为dw1000_spi_dev的设备节点(含cs-gpios)
 * 具体写法见anchor_firmware/boards/下的overlay模板文件。
 */

#include <zephyr/kernel.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/irq.h>
#include <string.h>

#include "port_platform_zephyr.h"
#include "deca_device_api.h"   /* 声明dwt_isr() */

#define DW1000_SPI_NODE DT_NODELABEL(dw1000_spi_dev)

/* 上电初期DW1000要求SPI时钟不超过约3MHz,配置好之后才能切到更高速率。
 * 用同一个spi_dt_spec拿到总线句柄和片选配置,频率单独用一份可修改的
 * spi_config副本控制,port_set_dw1000_slowrate/fastrate切换的就是
 * 这份副本里的frequency字段。 */
static const struct spi_dt_spec dw1000_spi =
    SPI_DT_SPEC_GET(DW1000_SPI_NODE, SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_OP_MODE_MASTER, 0);
static struct spi_config dw1000_spi_cfg;

#define DW1000_SPI_FREQ_SLOW_HZ  2000000U  /* 2MHz,和官方示例的slowrate档一致 */
#define DW1000_SPI_FREQ_FAST_HZ  8000000U  /* 8MHz,和官方示例的fastrate档一致 */

/* GPIO用"zephyr,user"节点里声明的属性名取值,对应overlay里的
 * dw1000-rst-gpios / dw1000-irq-gpios */
static const struct gpio_dt_spec rst_gpio =
    GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), dw1000_rst_gpios);
static const struct gpio_dt_spec irq_gpio =
    GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), dw1000_irq_gpios);

static struct gpio_callback irq_cb_data;
static struct k_work dwt_isr_work;

/* 真正处理DW1000中断的地方——这里是工作队列的线程上下文,不是中断
 * 上下文,可以安全地做SPI这种需要阻塞等待完成信号的操作。 */
/* 真正的跨线程互斥保护:decamutexon/off(关GPIO中断触发)只能防止
 * "新的"中断被触发,挡不住"已经在工作队列线程里跑着"的dwt_isr()
 * 继续执行——工作队列线程和应用层发送数据的线程(比如Anchor 0
 * 周期性发SYNC帧那个线程)是两个真正独立、会被系统调度器随时切换的
 * 线程,只关中断不足以防止两者同时摸SPI总线。这里用一个真正的互斥锁,
 * 同时保护"处理收到的数据"(dwt_isr_work_handler内部)和"应用层自己
 * 发送数据"这两类操作,确保任何时刻只有一方在真正碰SPI/decadriver
 * 内部状态。 */
K_MUTEX_DEFINE(dw1000_access_mutex);

void port_platform_zephyr_lock(void) {
    k_mutex_lock(&dw1000_access_mutex, K_FOREVER);
}

void port_platform_zephyr_unlock(void) {
    k_mutex_unlock(&dw1000_access_mutex);
}

static void dwt_isr_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    port_platform_zephyr_lock();
    dwt_isr();
    port_platform_zephyr_unlock();
    /* dwt_isr()内部会清除已处理事件对应的状态位,处理完之后重新打开
     * DW1000这根中断,继续监听下一次事件 */
    gpio_pin_interrupt_configure_dt(&irq_gpio, GPIO_INT_LEVEL_HIGH);
}

/* DW1000 IRQ引脚触发时,只做两件事:关掉这根中断(防止在工作队列真正
 * 处理完之前反复重入)、把真正的处理工作丢给工作队列——绝对不在这里
 * 直接调用dwt_isr()。
 *
 * 关键教训(踩过的坑):dwt_isr()内部会做SPI读写,而SPI读写在Zephyr里
 * 依赖SPI外设自己的"传输完成"中断来唤醒等待中的驱动代码。如果我们在
 * GPIO中断上下文里直接调用dwt_isr(),相当于在一个中断处理过程中去
 * 阻塞等待另一个中断(SPI完成中断)——这两者的优先级/上下文关系很容易
 * 导致SPI完成中断没法正常抢占执行,SPI驱动只能干等到超时,这正是
 * 之前反复出现"Timeout waiting for transfer complete"的根本原因。
 * 挪到工作队列的线程上下文之后,SPI的阻塞等待才能正常工作。 */
static void dw1000_irq_handler(const struct device *dev, struct gpio_callback *cb,
                                uint32_t pins) {
    ARG_UNUSED(dev);
    ARG_UNUSED(cb);
    ARG_UNUSED(pins);
    gpio_pin_interrupt_configure_dt(&irq_gpio, GPIO_INT_DISABLE);
    k_work_submit(&dwt_isr_work);
}

int port_platform_zephyr_init(void) {
    if (!spi_is_ready_dt(&dw1000_spi)) {
        return -1;
    }
    if (!gpio_is_ready_dt(&rst_gpio) || !gpio_is_ready_dt(&irq_gpio)) {
        return -1;
    }

    dw1000_spi_cfg = dw1000_spi.config;
    dw1000_spi_cfg.frequency = DW1000_SPI_FREQ_SLOW_HZ; /* 上电先用慢速档 */

    /* 复位引脚默认先配置成输入(不驱动),对应DW1000_RST在不使用时应处于
     * 高阻态,不能被外部一直拉着 */
    gpio_pin_configure_dt(&rst_gpio, GPIO_INPUT);

    gpio_pin_configure_dt(&irq_gpio, GPIO_INPUT);
    /* 只注册回调,先不打开中断触发——这个时候DW1000芯片本身还没有
     * 被dwt_initialise()/dwt_configure()/dwt_setinterrupt()配置好,
     * 过早打开物理中断,一旦芯片在这个阶段有任何异常电平变化,
     * 会在驱动完全准备好之前就触发dwt_isr(),可能导致中断状态从
     * 一开始就被搞乱。真正打开中断的时机交给
     * port_platform_zephyr_enable_irq(),由应用层在DW1000完全配置好
     * 之后显式调用 */
    gpio_init_callback(&irq_cb_data, dw1000_irq_handler, BIT(irq_gpio.pin));
    gpio_add_callback(irq_gpio.port, &irq_cb_data);
    k_work_init(&dwt_isr_work, dwt_isr_work_handler);

    return 0;
}

int port_platform_zephyr_enable_irq(void) {
    /* 改成电平触发(LEVEL_HIGH),不用边沿触发(EDGE_RISING)。
     * DW1000的中断信号是电平性质的:只要有未处理的事件就一直保持
     * 高电平,直到主机处理并清除状态才会变回低电平——不是"跳变一下
     * 就完事"的脉冲信号。用边沿触发的话,一旦这个信号在我们开始监听
     * 之前(或者监听那一刻)就已经是高电平,就永远等不到新的"从低到高"
     * 跳变,会一直卡死。改成电平触发后,只要信号是高电平,不管什么
     * 时候开始监听,都能立刻触发,而且信号只要没被处理、一直保持高,
     * 后续也能持续可靠地触发(不依赖"跳变"这个瞬时动作)。 */
    return gpio_pin_interrupt_configure_dt(&irq_gpio, GPIO_INT_LEVEL_HIGH);
}

/* 官方nRF5示例里这个函数是空实现(IRQ的实际接线在main.c里另外做),
 * 这里保持接口存在、内部为空,是为了和deca_device.c/官方示例的调用点
 * 保持一致,真正的IRQ接线已经在port_platform_zephyr_init()里做完了 */
void setup_DW1000RSTnIRQ(int enable) {
    ARG_UNUSED(enable);
}

void reset_DW1000(void) {
    /* 时序照抄官方nRF5版本:输出拉低 -> 延时2ms -> 配置回输入(松开复位脚,
     * 让外部上拉电阻把电平拉回高)-> 再延时2ms。
     * 注意:DW1000_RST不能被外部驱动为高电平,只能拉低或者放开(输入态)。 */
    gpio_pin_configure_dt(&rst_gpio, GPIO_OUTPUT_INACTIVE);
    k_msleep(2);
    gpio_pin_configure_dt(&rst_gpio, GPIO_INPUT);
    k_msleep(2);
}

/* 官方示例里这两个函数也是空实现,DW1000的唤醒在这些基础示例里
 * 没有真正用到(只在更复杂的低功耗场景才需要),先保持接口存在 */
void port_wakeup_dw1000(void) {}
void port_wakeup_dw1000_fast(void) {}

void port_set_dw1000_slowrate(void) {
    dw1000_spi_cfg.frequency = DW1000_SPI_FREQ_SLOW_HZ;
}

void port_set_dw1000_fastrate(void) {
    dw1000_spi_cfg.frequency = DW1000_SPI_FREQ_FAST_HZ;
}

void deca_sleep(unsigned int time_ms) {
    k_msleep(time_ms);
}

decaIrqStatus_t decamutexon(void) {
    /* 改成只禁用DW1000这一根GPIO中断,不再用irq_lock()全局关中断。
     * 原因(踩过的坑):irq_lock()会连Zephyr SPI驱动自己依赖的"传输
     * 完成"中断也一起关掉,导致SPI驱动在临界区里发起的读写操作
     * 永远等不到完成信号,大量报"Timeout waiting for transfer
     * complete"。这里只需要防止DW1000中断处理函数在临界区执行期间
     * 重入,不需要动全局中断。 */
    gpio_pin_interrupt_configure_dt(&irq_gpio, GPIO_INT_DISABLE);
    return 0;
}

void decamutexoff(decaIrqStatus_t s) {
    ARG_UNUSED(s);
    gpio_pin_interrupt_configure_dt(&irq_gpio, GPIO_INT_LEVEL_HIGH);
}

/*
 * SPI传输说明:DW1000的SPI协议是"header + body"连续一次传输完成,
 * header部分是地址/命令字节,body部分是真正读写的数据。
 * 用Zephyr的spi_buf/spi_buf_set把这两段拼成一次transceive即可,
 * 不需要像官方nRF5版本那样自己手动拼一个大数组再一次性发送。
 *
 * buf设为NULL是Zephyr SPI驱动认可的合法用法:
 *   - 在tx方向上,NULL表示"这段不关心发什么",驱动会自动补0
 *   - 在rx方向上,NULL表示"这段收到的数据不需要保存",驱动会丢弃
 */
int writetospi(uint16 headerLength, const uint8 *headerBuffer,
               uint32 bodylength, const uint8 *bodyBuffer) {
    struct spi_buf tx_bufs[2] = {
        { .buf = (void *)headerBuffer, .len = headerLength },
        { .buf = (void *)bodyBuffer,   .len = bodylength },
    };
    struct spi_buf_set tx_set = { .buffers = tx_bufs, .count = 2 };

    int ret = spi_write(dw1000_spi.bus, &dw1000_spi_cfg, &tx_set);
    return (ret == 0) ? 0 : -1;
}

int readfromspi(uint16 headerLength, const uint8 *headerBuffer,
                 uint32 readlength, uint8 *readBuffer) {
    struct spi_buf tx_bufs[2] = {
        { .buf = (void *)headerBuffer, .len = headerLength },
        { .buf = NULL,                  .len = readlength },
    };
    struct spi_buf_set tx_set = { .buffers = tx_bufs, .count = 2 };

    struct spi_buf rx_bufs[2] = {
        { .buf = NULL,       .len = headerLength },
        { .buf = readBuffer, .len = readlength },
    };
    struct spi_buf_set rx_set = { .buffers = rx_bufs, .count = 2 };

    int ret = spi_transceive(dw1000_spi.bus, &dw1000_spi_cfg, &tx_set, &rx_set);
    return (ret == 0) ? 0 : -1;
}
