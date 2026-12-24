# 全地形协同机器人自主小车代码

全地形协同机器人自主小车的嵌入式控制代码，基于 **STM32F407**（STM32CubeMX + HAL 库），使用 **Keil MDK-ARM** 工程开发。

## 主要功能

- **电机驱动**：多路 PWM 驱动电机，支持前进、后退、左右转和差速控制（`Motor`）
- **循迹控制**：ADC/DMA 采集灰度传感器数据，PID 闭环调节车速与方向（`PID`）
- **舵机控制**：多路舵机完成抓取、投放等动作（`Servo`）
- **红外检测**：红外传感器检测箱子并计次（`hongwai`）
- **状态机与通信**：串口与视觉模块通信，主流程为「视觉搜寻物块 → 转向找线 → 循迹 → 全黑区域冲刺 → 箱子投递 → 终点停止」（`Core/Src/main.c`）
- **外设**：USART1/USART3、ADC、I2C、TIM、DMA 等

## 目录结构

| 目录 | 说明 |
| --- | --- |
| `Core/` | CubeMX 生成的应用代码：`main.c`、外设初始化、中断处理 |
| `Drivers/` | STM32F4 HAL 驱动库与 CMSIS |
| `MDK-ARM/` | Keil 工程 `car2.uvprojx`，以及 `Motor`、`PID`、`Servo`、`hongwai` 模块源码 |

## 编译方式

1. 用 Keil MDK-ARM 打开 `MDK-ARM/car2.uvprojx`
2. 确认目标芯片为 STM32F407
3. 编译（F7）并通过 ST-Link 下载到小车

> 编译产物（`MDK-ARM/car2/` 下的 `.o`、`.axf`、`.hex` 等）已通过 `.gitignore` 排除，可在本地重新编译生成。
