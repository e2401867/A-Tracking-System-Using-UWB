# A tracking System by using UWB

## The thery 

1. **Why Ultro Band Width is better than Bluetooth or Wifi in real time communicaiton**

Basing on Shannon–Hartley theorem, any 
```math
C = B \log_2(1 + S/N)
```



3. 排查清楚了驱动分两部分:
   - `deca_device.c`等驱动本体——**不依赖任何nRF5 SDK头文件**,只通过几个
     抽象函数(`writetospi`/`readfromspi`/`deca_sleep`/`decamutexon`/
     `decamutexoff`)访问硬件,是真正可移植的部分
   - `port/port_platform.c`——这个是**直接写死在nRF5 SDK上的**
     (`#include`了`nrf_drv_spi.h`等一堆nRF5专属头文件),不能直接用
3. 对照官方两处真实代码,写了一份`port_platform_zephyr.c`,用Zephyr自己的
   SPI/GPIO API重新实现了这几个抽象函数,函数名和参数完全对齐官方接口,
   `deca_device.c`不用改一行代码:
   - 对照`deca_driver/port/port_platform.c`确认了`reset_DW1000()`的具体
     时序(拉低→延时→配置成输入松开→延时)
   - 对照`examples/ss_twr_init_int/main.c`确认了真实的中断驱动收发模式
     (IRQ引脚上升沿→调用`dwt_isr()`→由它内部分发到你注册的回调)

![sea](assets/sea.jpg)



## 验证到什么程度,诚实说清楚





- **`deca_device.c`本体**:用`gcc -fsyntax-only`做过语法检查,**确认能干净
  编译通过**,证明它确实不依赖任何nRF5/Zephyr专属的东西
- **`port_platform_zephyr.c`(我新写的Zephyr移植层)**:**没有办法在这个环境
  里用真实的Zephyr SDK头文件做完整编译验证**——这里没有安装Zephyr工具链,
  所以这部分我是靠仔细核对Zephyr官方文档记载的API用法(`spi_dt_spec`、
  `gpio_dt_spec`、`GPIO_DT_SPEC_GET`这些)写出来的,逻辑上应该是对的,但
  **你需要在你自己有真实Zephyr环境的机器上先跑一次编译**,如果报错,大概率
  是API细节(比如某个宏名字、参数顺序)对不上你具体的Zephyr版本,把报错信息
  发给我,我可以帮你对照具体版本文档修。

## 你还要做的事,按顺序

1. **确认DW1000的SPI/复位/中断具体接在哪几个GPIO引脚上**——`overlay模板`
   文件里的引脚号(17、18、19)是占位符,不是真实值,需要你查
   DWM1001-DEV的原理图(你之前上传过schematic那一页),或者看
   `foldedtoad/dwm1001`这个board port自己有没有已经定义好这些引脚
2. 把`third_party/decadriver/`整个文件夹放进你的项目根目录
3. 把`overlay模板`文件改好真实引脚号,放到你对应board的overlay位置
   (通常是`boards/<你的board名>.overlay`)
4. 用之前给你的`CMakeLists.txt`(已经更新成引用这些真实路径了)编译试试
5. 如果编译报错,把完整报错信息发我

## 一个重要提醒

`vnd,spi-device`这个compatible字符串是Zephyr自带的**测试用**通用SPI设备
绑定,大多数标准west workspace会带,但不保证100%——如果编译时提示这个
compatible找不到对应的devicetree binding,说明你的workspace没有这个文件,
到时候需要我再帮你写一个几行的自定义yaml绑定文件,补上就行,不是大问题。
