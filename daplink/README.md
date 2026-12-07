# DAPLink 调试配置（Horco 无线 DAP Lite）

本目录是 `robotic_arm` 的 DAPLink 调试配置，结构与 `robotic_arm` 工程完全一致。
CLion 的 **DAP-LINK** 调试服务器（`.idea/debugServers/DAP_LINK.xml`）引用这里的 `dap-h7.cfg`。

## ⚠️ 最重要的一条

这套是 **Horco 无线 DAP 调试器 Lite**（ESP32-S3），一套两只：

- **蓝色 = 主机** → 插电脑（USB 走 CMSIS-DAP）
- **绿色 = 从机** → 只接开发板 SWD，**绝对不要插电脑 USB**

两个模块同时插电脑会让 CMSIS-DAP 命令全部超时（电脑实际在和从机说话）。
只插蓝色主机时，OpenOCD 立刻正常。

## 接线

| 绿模块 | 开发板 P13（SWD 排针） |
|---|---|
| 3V3 | 1 脚（由板子供电） |
| GND | 2 脚 |
| SWCLK | 3 脚（PA14） |
| SWDIO | 4 脚（PA13） |

板子的 SWD 排针**没有 NRST**，所以复位走 SYSRESETREQ（`target/stm32h7x.cfg` 自带）。

## 文件

| 文件 | 用途 |
|---|---|
| `dap-h7.cfg` | **默认**：CMSIS-DAP + SWD + 1 MHz，不依赖 NRST |
| `dap-h7-nrst.cfg` | 飞线接了 NRST 时用：`connect_assert_srst`，能救跑飞的芯片 |
| `check-probe.bat` | 一键自检探针 |

## 与 robotic_arm 的差异

只有一处：本工程 SPI6 时钟不同。

| 工程 | PCLK4 | SPI6 分频 | SPI6 速率 | 复位字节 |
|---|---|---|---|---|
| robotic_arm | 64 MHz | /32 | 2.000 MHz | 16（64 µs） |
| robotic_arm | 137.5 MHz | /64 | 2.148 MHz | 16（59.5 µs） |

WS2812 的时序参数都在 `bsp/ws2812/` 里，改分频时记得同步 `BSP_WS2812_RESET_BYTES`。

## 命令行用法

```bat
:: 只烧录
openocd -f daplink\dap-h7.cfg -c "program cmake-build-debug\robotic_arm.elf verify reset exit"

:: 起 GDB server（CLion 用的就是这个）
openocd -f daplink\dap-h7.cfg
```

端口：GDB `3333`，telnet `4444`。

## 排错

| 现象 | 原因 |
|---|---|
| `CMSIS-DAP command CMD_INFO failed` | 两个模块都插了电脑 / 插的是从机 / 射频未配对 |
| `init mode failed (unable to connect to the target)` | 板子没供电、SWDIO 与 SWCLK 接反、绿模块没接到板子 |
| `timed out while waiting for target halted` | SWD 太快：把 `adapter speed` 改成 500 |
| `arm-none-eabi-ld: unrecognized option '--major-image-version'` | `cmake/gcc-arm-none-eabi.cmake` 的编译器守卫被 CubeMX 覆盖了，重新贴回 |
