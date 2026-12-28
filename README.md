# flydragon

基于 **STM32F103C8T6** 的四旋翼飞控固件（STM32CubeMX 外设配置 + ST HAL 库 + Keil MDK 工程）。控制逻辑已拆到不依赖 HAL 的 `App/`，可在宿主机直接测试。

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
| `App/` | 纯逻辑层，不依赖 HAL：`control`、`flight_state`、`protocol`、`rc_map`、`mixer`、`pid`、`fc_config` |
| `Core/` | CubeMX 生成的外设初始化与 `main.c`；`main.c` 只组装传感器快照、调用 `control_step()` 并写 PWM |
| `Drivers_Custom/` | 自有驱动：`nrf24l01/`、`mpu6050/`（含软件 I2C） |
| `ThirdParty/invensense/` | InvenSense DMP 第三方驱动，许可说明见该目录 README |
| `Drivers/` | ST HAL 与 CMSIS |
| `MDK-ARM/` | Keil MDK 工程 `flydragon.uvprojx` 与启动文件 |
| `tests/` | 宿主机单元测试、混控 property 检查、重构前行为回放 |
| `docs/` | 重构路线与分阶段验收 |
| `flydragon.ioc` | STM32CubeMX 工程文件 |

## 宿主机测试

需要 CMake 和 C 编译器，不需要飞控板：

```sh
make test
make check
```

当前验收（宿主机实测）：

- 44 个单元测试通过，覆盖 PID、摇杆映射、协议、混控、解锁状态机和控制保护
- 混控 property 检查 758,131 组油门与三轴输出组合，四路输出全部在 `[0, 999]`
- 560 tick 行为回放与重构前基线 `a7dd2b6` 逐拍一致，包含解锁、姿态响应、倾角保护、失效保护、PID 在线更新和遥控超时

## 固件编译

ARM gcc 构建需要 `arm-none-eabi-gcc`：

```sh
make
make size
```

产物在 `build/firmware/`：`flydragon.elf`、`flydragon.bin`、`flydragon.hex` 和链接 map。自有代码使用 `-Wall -Wextra -Werror`；HAL/CMSIS/InvenSense 第三方警告单独隔离。CI 会运行项目一致性检查、宿主机测试和 ARM gcc 构建。

Keil MDK 仍可打开 `MDK-ARM/flydragon.uvprojx`（器件 STM32F103C8，ARMCC V5）编译。当前无可用板子，Keil 实际构建和实机时序尚未验证。

## 架构演进方向（Roadmap）

1. **分层解耦**：继续将驱动封装为 `bsp_imu` / `bsp_rc` / `bsp_motor`，纯算法层保留 `pid` / `mixer`，应用层演进为 `fc_state` / `fc_ctrl` / `fc_telemetry`。
2. **确定性多速率调度**：启用已配置的 `TIM1`（1kHz）作为节拍时基替代 `HAL_Delay(10)`，按 200Hz（内环+混控）/ 100Hz（外环与安全仲裁）/ 50Hz（遥控）/ 10Hz（LED 与遥测）分频调度。
3. **纵深安全加固**：增加低油门怠速保护（防止去饱和抬高油门）、硬件看门狗（IWDG）、IMU 启动自检与零偏标定闸门；解锁持续确认，上锁立即生效。
4. **协议规范化**：无线帧增加帧头、序号、开关位与 CRC16 校验，Roll/Pitch 与 Yaw 参数分离。配置已集中到 `App/fc_config.h`，`flydragon.ioc` 中 `TIM2.Prescaler=179` 已同步。
5. **工程化与单测**：`arm-none-eabi-gcc` Makefile、CI 和宿主机单元测试已落地，后续随调度、安全和协议阶段继续扩展用例。

## 文档与注意事项

- [docs/重构升级方案.md](docs/重构升级方案.md)：路线 A 分阶段计划、已确认约束和后续验收
- [项目分析与优化方案.md](项目分析与优化方案.md)：历史问题分析与逐文件复核记录，旧路径和行号不代表当前代码
- **解锁 / 上锁动作**：油门最低 + 偏航最左保持 1.5s 解锁；油门最低 + 偏航最右手动上锁。
- 主循环周期 10ms（`HAL_Delay(10)`），PID 的 dt 由 DWT 周期计数器实测；`printf` 重定向到 USART1。
- 控制参数默认值、混控符号、解锁手势、保护阈值和 PWM 频率在阶段 1 重构中保持不变。
