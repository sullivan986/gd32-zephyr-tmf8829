# GD32VW553 TMF8829 深度相机显示示例

基于 **GD32VW553-IOT-V2** 开发板（主控 GD32VW553HMQ7，RISC-V N307 内核）的
TMF8829 飞行时间（dToF）深度传感器显示程序。

程序把 TMF8829 的 48×32 深度图做双线性插值，铺满 1.3 寸 240×240 ST7789 屏幕，
同时通过板载 USB 串口打印运行日志。

> **依赖**：本仓库只包含应用层代码。GD32VW553 的 SoC/板级移植、UART/GPIO/DMA/SPI
> 驱动和 devicetree 绑定位于独立的 Zephyr 模块：
> **<https://github.com/sullivan986/zephyr_GD32>**（`sullivan986/zephyr_GD32`）。
> 构建前需要先获取该模块，详见「依赖与构建环境」。

## 硬件清单

| 器件 | 型号 / 规格 |
|------|-------------|
| 开发板 | 萤火工场 GD32VW553-IOT-V2（板载 CH340N USB 转串口） |
| 屏幕 | fp-133hsc01g，1.3 寸 240×240，驱动 IC ST7789，4 线 SPI，12 Pin，3.3 V |
| 传感器 | ams OSRAM TMF8829（48×32 dToF ToF 传感器，SPI 接口） |

## 接线

GD32VW553 只有一个通用 SPI 控制器（SPI0），因此 TMF8829 与屏幕共用
SCK / MOSI / MISO，用各自的 GPIO 片选区分；两者分别在 `cs-gpios` 数组中占索引 0
和索引 1。

### 需要共用（同一根线分叉接到两个模块）的信号

| MCU 引脚 | 信号 | 接到屏幕 fp-133hsc01g | 接到 TMF8829 |
|----------|------|------------------------|--------------|
| **PA11** | SPI0_SCK (AF0) | SCL（9 脚） | SCLK / GPIO2 |
| **PA9**  | SPI0_MOSI (AF0) | SDA（10 脚） | MOSI / GPIO0 |
| **PA10** | SPI0_MISO (AF0) | 不接（屏幕只写） | MISO / GPIO3 |
| **3V3**  | 电源 | VDD（4 脚）、LEDA（3 脚） | VDD、VDDIO、EN |
| **GND**  | 地 | GND（1/5/6/12 脚）、LEDK（2 脚） | GND |

### 只接屏幕

| MCU 引脚 | 功能 | 接到屏幕 |
|----------|------|----------|
| **PA12** | GPIO 片选（`cs-gpios[0]`） | CS（8 脚） |
| **PA13** | GPIO 数据/命令选择 | D/C（7 脚） |
| **PA14** | GPIO 硬件复位（低有效） | RESET（11 脚） |

屏幕 12 脚定义：1/5/6/12 GND，2 LEDK，3 LEDA，4 VDD，7 D/C，8 CS，9 SCL，
10 SDA，11 RESET（LEDA/LEDK 为背光 LED 正负极）。

### 只接 TMF8829

| MCU 引脚 | 功能 | 接到 TMF8829 |
|----------|------|--------------|
| **PA15** | GPIO 片选（`cs-gpios[1]`） | CSN / GPIO1 |
| — | 中断输出 | INT 悬空（驱动轮询寄存器，不使用中断） |

### 接线示意

```
           GD32VW553-IOT-V2
         ┌──────────────────┐
  PA9 ───┤ 5  SPI0_MOSI     ├──┬── LCD SDA   (10)
         │                  │  └── TMF MOSI
  PA10 ──┤ 6  SPI0_MISO     ├───── TMF MISO
  PA11 ──┤ 7  SPI0_SCK      ├──┬── LCD SCL   (9)
         │                  │  └── TMF SCLK
  PA12 ──┤ 8  GPIO          ├───── LCD CS    (8)
  PA13 ──┤ 15 GPIO          ├───── LCD D/C   (7)
  PA14 ──┤ 14 GPIO          ├───── LCD RESET (11)
  PA15 ──┤ 13 GPIO          ├───── TMF CSN
  3V3 ───┤ 17 VCC           ├──┬── LCD VDD (4), LEDA (3)
         │                  │  └── TMF VDD/VDDIO, EN
  GND ───┤ 4/29 GND         ├──┬── LCD GND (1/5/6/12), LEDK (2)
         │                  │  └── TMF GND
         └──────────────────┘
```

### 不要占用的板载引脚

| 引脚 | 用途 |
|------|------|
| PA4 / PA5 / PA6 / PA7 / PB3 / PB4 | 板载 QSPI Flash（U4），复用会导致无法启动 |
| PB15 / PA8 | 板载 CH340N USB 串口（USART0，console 输出） |
| PB2 | 板载 LED D5（程序中用作心跳灯） |
| PB11 | 板载按键 K2 |
| PC8 | BOOT0（进入串口 Bootloader 用） |
| PB1 | BOOT1（默认 10 K 下拉） |
| NRST | 复位 |

## 依赖与构建环境

1. **Zephyr RTOS**：已验证版本 `v4.5.0-5815-gc13d467369c2`（4.5.99）。
2. **Zephyr SDK**：RISC-V 工具链，已验证 SDK 1.0.1。
3. **GD32VW553 Zephyr 移植模块**：
   <https://github.com/sullivan986/zephyr_GD32>

   克隆到任意目录，例如：

   ```sh
   git clone https://github.com/sullivan986/zephyr_GD32.git ~/dev/os/zephyr_GD32
   ```

   `CMakeLists.txt` 通过 `ZEPHYR_EXTRA_MODULES` 自动加载该模块，默认路径为
   `$HOME/dev/os/zephyr_GD32`，可通过环境变量 `ZEPHYR_GD32_PATH` 覆盖：

   ```sh
   export ZEPHYR_GD32_PATH=/path/to/zephyr_GD32
   ```

## 构建

```sh
./build.sh
```

或者手动执行：

```sh
west build -p always -b gd32vw553hmq7 .
```

生成文件：

- `build/zephyr/zephyr.bin`（用于串口烧录）
- `build/zephyr/zephyr.hex`
- `build/zephyr/zephyr.elf`

可选配置：

- `CONFIG_SPI_GD32VW55X_DMA=n`：关闭 SPI DMA，改用轮询方式收发（默认开启 DMA，
  TX 使用 DMA 通道 3、RX 使用通道 2，请求号均为 3）。
- 板级 overlay `boards/gd32vw553hmq7.overlay` 定义了屏幕与 TMF8829 的引脚、片选
  顺序（`cs-gpios` 索引）、SPI 频率（屏幕 20 MHz，TMF8829 10 MHz）以及 ST7789
  初始化参数。

## 烧录

芯片内置 ROM Bootloader，支持通过串口重新编程 Flash：

1. 将 **PC8（BOOT0）拉高**，PB1（BOOT1）保持低电平（板上有 10 K 下拉）；
2. 按一下复位键或重新上电，芯片进入 Bootloader。开发板的 USB-C 通过 CH340N
   连接 USART0（PB15/PA8），直接插 USB 即可；
3. PC 上使用原厂工具 **GD32AllInOneProgrammer**（或 GD32 Mass Production Tool），
   选择对应串口后点击 **Connect**；
4. 选择 `build/zephyr/zephyr.bin`（起始地址 `0x08000000`）并点击 **Download**；
5. 烧录完成后把 PC8 恢复为低电平，再按复位，从 `0x08000000` 启动应用。

## 运行说明

- 串口：USART0，115200 8N1（板载 CH340N，PB15 TX / PA8 RX）。
- 启动后先运行一次屏幕彩条测试（红/绿/蓝/白），随后初始化 TMF8829、上传固件
  并加载 48×32 配置，之后循环读取深度帧。
- 深度图经双线性插值覆盖整块 240×240 屏幕；颜色映射为近红 → 黄 → 绿 → 远蓝，
  无目标（0xFFFF）像素显示黑色，无效点不参与插值。
- 板载 LED D5（PB2）每帧翻转；串口每 2 秒打印一次帧率/读取耗时统计。

正常启动串口输出示例：

```
*** Booting Zephyr OS build v4.5.0-5815-gc13d467369c2 ***
GD32VW553-IOT-V2 TMF8829 depth viewer
...
LCD ready, blanking off: 0
TMF8829 init...
...
TMF8829 ready, 48x32 configuration loaded
TMF8829 running
TMF8829 48x32, 2 frames / 2000 ms, read 215 ms
```

## 目录结构

```
gd32vw553-test/
├── CMakeLists.txt                 加载应用源码与 zephyr_GD32 外置模块
├── build.sh                       一键构建脚本
├── prj.conf                       Kconfig：串口控制台、DMA/SPI、DISPLAY、日志等
├── boards/
│   └── gd32vw553hmq7.overlay      外设接线：ST7789 屏幕与 TMF8829 节点
├── dts/
│   └── bindings/sensor/
│       └── ams,tmf8829.yaml       TMF8829 SPI 设备绑定
└── src/
    ├── main.cpp                   初始化、深度图渲染（双线性插值）、显示输出
    ├── tmf8829.h / tmf8829.cpp    TMF8829 驱动（bootloader 上传、配置、帧解析）
    ├── tmf8829_regs.h             寄存器与协议常量
    ├── tmf8829_fw.h               TMF8829 应用固件镜像
    └── spi_con.h / spi_con.cpp    TMF8829 的 SPI 寄存器/块传输封装
```

屏幕驱动使用 Zephyr 官方显示栈（`CONFIG_DISPLAY`、`sitronix,st7789v` 与
`zephyr,mipi-dbi-spi`），未自带 LCD 驱动代码。
