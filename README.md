# 2025ROBOCON_R2

ROBOCON 2025 赛季「飞身上篮」哈尔滨工业大学竞技机器人队（HITCRT）R2 底层电控代码。

## 仓库内容

- `Inc/` 和 `Src/` 包含底盘控制、定位导航、遥控、执行机构、通信和 FreeRTOS 任务源码。
- `LWIP/` 包含本工程的以太网接口、网络初始化和协议栈配置。
- [2025_R2_down_1.ioc](2025_R2_down_1.ioc) 保存 STM32F407ZGTx 的引脚、时钟、外设和中间件配置。

## 构建依赖

| 组件 | 原工程版本 |
| --- | --- |
| STM32CubeMX | 6.13.0 |
| STM32Cube FW_F4 | V1.28.1 |
| Keil MDK / µVision | 5.38 |
| Arm Compiler 5 | 5.06 update 6 (build 750) |
| Keil.STM32F4xx_DFP | 2.13.0 |
| ARM.CMSIS | 5.9.0 |

在 CubeMX 中安装 STM32Cube FW_F4 V1.28.1。生成工程时，CubeMX 会从该固件包复制 STM32 HAL、CMSIS、FreeRTOS（CMSIS-RTOS2）、LwIP 和 LAN8742 PHY 驱动。在 Keil Pack Installer 中安装表中的两个软件包。

## 恢复 Keil 工程

1. 将 `.ioc` 复制到空目录并用 STM32CubeMX 打开。确认固件包为 V1.28.1、Toolchain / IDE 为 `MDK-ARM V5.32`，执行 **Generate Code**。
2. 将仓库的 `Inc/`、`Src/` 分别复制到生成工程的 `Core/Inc/`、`Core/Src/`，并将仓库的 `LWIP/` 复制到生成工程根目录。用仓库中的文件覆盖生成工程的同名文件。
3. 用 µVision 打开 `MDK-ARM/2025_R2_down_1.uvprojx`。在目标选项中选择 Arm Compiler 5，启用 **Use MicroLIB** 和 **C99 Mode**，确认有 `USE_HAL_DRIVER` 与 `STM32F407xx` 两个宏定义。
4. 将 `Core/Src/` 中尚未列入 Keil 工程的 `.c` 文件加入目标，再执行 **Rebuild**。

## 另附R2帅照一张

![HITCRT R2 赛场照片](assets/r2-robocon2025.jpg)
