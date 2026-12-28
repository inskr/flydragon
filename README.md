# flydragon

基于 STM32F103C8T6 的四旋翼飞控固件：STM32CubeMX 生成外设配置 + HAL 库，Keil MDK 工程。

## 功能

- **姿态解算**：MPU6050，使用片上 DMP 输出 pitch / roll / yaw
- **遥控接收**：NRF24L01（SPI2），33 字节数据帧：4 通道 16 位原始值（大端）+ 6 个 PID 参数（每字节 /10，未解锁时才接受）
- **控制**：串级 PID，角度外环 + 角速度内环，带 dt；微分先行、D 项一阶低通、积分分离
- **安全**：解锁状态机（上锁 / 解锁 / 失效保护），遥控 300ms 超时、IMU 50ms 超时，倾角 45° 告警 / 75° 停机，油门斜率限制
- **输出**：4 路 PWM，TIM2 400Hz（ARR = 999），油门 1000~2000 映射到 60~999

## 目录结构

| 路径 | 说明 |
|---|---|
| `Core/` | CubeMX 生成的外设初始化代码（GPIO / SPI2 / TIM1 / TIM2 / USART1 / USART3） |
| `MyCode/` | 飞控主体：`remote.c/h`（遥控解析、状态机、混控）、`pid.c/h`、`mpu6050.c/h`、`inv_mpu*.c/h`（DMP 驱动）、`IIC.c/h` |
| `MDK-ARM/` | Keil MDK 工程 `flydragon.uvprojx`、启动文件、NRF24L01 驱动（`MDK-ARM/USER/`） |
| `Drivers/` | ST HAL 库与 CMSIS |
| `flydragon.ioc` | STM32CubeMX 工程文件 |

## 编译

1. 用 Keil MDK 打开 `MDK-ARM/flydragon.uvprojx`（器件 STM32F103C8，ARMCC V5）
2. 编译并下载到飞控板

## 文档

[项目分析与优化方案.md](项目分析与优化方案.md)：硬件与软件架构分析、问题清单、优化方案、调试步骤和逐文件复核记录。

## 备注

- 主循环周期 10ms（`HAL_Delay(10)`），PID 的 dt 由 DWT 周期计数器实测
- `printf` 重定向到 USART1
