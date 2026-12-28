# flydragon

基于 **STM32F103C8T6** 的四旋翼飞控固件（STM32CubeMX 外设配置 + ST HAL 库 + Keil MDK 工程）。

## 核心功能

- **姿态解算**：MPU6050（软件 I2C），使用片上 DMP 输出 `pitch` / `roll` / `yaw`，原始陀螺仪用于内环角速度反馈
- **遥控接收**：NRF24L01（SPI2），32 字节有效载荷：4 通道 16 位原始值（大端）+ 6 个 PID 参数（每字节 `/10`，仅未解锁时生效）
- **控制算法**：串级 PID（角度外环 + 角速度内环，带 DWT 实测 `dt`），支持微分先行、D 项一阶低通、积分分离及混控去饱和
- **安全机制**：上锁 / 解锁 / 失效保护状态机，遥控 300ms 超时、IMU 50ms 超时，倾角 45° 限油门 / 75° 停机锁死，油门斜率限制
- **电机输出**：4 路 PWM（TIM2 400Hz，`ARR = 999`），油门 `1000~2000` 映射到 `60~999`

## 硬件与外设映射

| 模块 | 接口 / 引脚 | 说明 |
|---|---|---|
| 电机 PWM（M1~M4） | `TIM2 CH1~CH4`（`PA0~PA3`） | 400Hz，`ARR = 999`（`Prescaler = 179`） |
| NRF24L01 | `SPI2`（`PB13/14/15`），`CSN=PB12`，`CE=PA11`，`IRQ=PA12` | 2.4GHz 遥控接收 |
| MPU6050 | 软件 I2C（`SCL=PB6`，`SDA=PB7`） | DMP 姿态 + 陀螺仪原始数据 |
| 调试串口 | `USART1`（`PA9/PA10`，115200） | `printf` 重定向输出 |
| 预留串口 / 定时器 | `USART3`（`PB10/PB11`），`TIM1`（1kHz） | 预留扩展 / 固定周期调度 |

## 目录结构

| 路径 | 说明 |
|---|---|
| `Core/` | CubeMX 生成的外设初始化与中断入口（GPIO / SPI2 / TIM1 / TIM2 / USART1 / USART3） |
| `MyCode/` | 飞控主体：`remote.c/h`（遥控解析、状态机、控制与混控）、`pid.c/h`、`mpu6050.c/h`、`inv_mpu*.c/h`（DMP 驱动）、`IIC.c/h` |
| `MDK-ARM/` | Keil MDK 工程 `flydragon.uvprojx`、启动文件、NRF24L01 驱动（`MDK-ARM/USER/`） |
| `Drivers/` | ST HAL 库与 CMSIS |
| `flydragon.ioc` | STM32CubeMX 工程文件 |

## 编译与检查

### 1. Keil MDK（固件编译与烧录）

1. 用 Keil MDK 打开 `MDK-ARM/flydragon.uvprojx`（器件 `STM32F103C8`，ARMCC V5）
2. 编译并下载到飞控板

### 2. Linux / CI 交叉编译与静态检查

在安装了 `gcc-arm-none-eabi`、`libnewlib-arm-none-eabi` 和 `cppcheck` 的 Linux 环境下，可执行语法与告警检查：

```bash
CFLAGS="-mcpu=cortex-m3 -mthumb -DUSE_HAL_DRIVER -DSTM32F103xB -Os -Wall -Wextra \
  -ICore/Inc -IDrivers/STM32F1xx_HAL_Driver/Inc -IDrivers/STM32F1xx_HAL_Driver/Inc/Legacy \
  -IDrivers/CMSIS/Device/ST/STM32F1xx/Include -IDrivers/CMSIS/Include \
  -IMDK-ARM/USER/Inc -IMyCode"

for f in Core/Src/*.c MyCode/*.c MDK-ARM/USER/Src/*.c; do
  arm-none-eabi-gcc $CFLAGS -fsyntax-only "$f"
done
```

## 架构演进方向（Roadmap）

1. **分层解耦**：将 `MyCode/remote.c` 拆分为驱动层（`bsp_imu` / `bsp_rc` / `bsp_motor`）、纯算法层（`pid` / `mixer`）与应用层（`fc_state` / `fc_ctrl` / `fc_telemetry`），以结构体传参替代 `main.h` 全局裸变量。
2. **确定性多速率调度**：启用已配置的 `TIM1`（1kHz）作为节拍时基替代 `HAL_Delay(10)`，按 200Hz（内环+混控）/ 100Hz（外环）/ 50Hz（遥控）/ 10Hz（状态机与遥测）分频调度。
3. **纵深安全加固**：增加低油门怠速保护（防止去饱和抬高油门）、上锁防抖、硬件看门狗（IWDG）、IMU 启动自检与零偏标定闸门。
4. **协议与配置规范化**：无线帧增加帧头、开关位与 CRC8 校验，Roll/Pitch 与 Yaw 参数分离；同步 `flydragon.ioc` 中 `TIM2.Prescaler=179` 避免 CubeMX 重新生成回退为 10Hz。
5. **工程化与单测**：补充 `arm-none-eabi-gcc` 的 `Makefile` / CI，并对纯 C 算法与状态机模块增加宿主机单元测试。

## 文档与注意事项

- 详细问题清单、逐文件复核与调试流程见 [项目分析与优化方案.md](项目分析与优化方案.md)。
- **CubeMX 同步提示**：当前 `Core/Src/tim.c` 中 `TIM2.Prescaler` 已手动改为 `179`（400Hz），但 `flydragon.ioc` 仍为 `7199`（10Hz）；重新生成代码前请先在 CubeMX 中同步修改。
- **解锁 / 上锁动作**：油门最低 + 偏航最左保持 1.5s 解锁；油门最低 + 偏航最右手动上锁。
