# flydragon

基于 **STM32F103C8T6** 的四旋翼飞控固件（STM32CubeMX 外设配置 + ST HAL 库 + Keil MDK 工程）。代码按 `BSP/`（硬件封装）/ `Algo/`（纯算法）/ `App/`（应用逻辑）分层，Algo 与 App 不依赖 HAL，可在宿主机直接测试。

## 核心功能

- **姿态解算**：MPU6050（软件 I2C），使用片上 DMP 输出 `pitch` / `roll` / `yaw`，原始陀螺仪经上电零偏标定后用于内环角速度反馈
- **遥控接收**：NRF24L01（SPI2），协议 v2（32 字节小端帧）：`magic (0xA5)` + 序号 + 4 通道 `uint16`（900..2100）+ 开关位 + 分轴调参（`Kp/Ki/Kd` 定点 `/1000`，仅未解锁时生效）+ `CRC16-CCITT`，见 [docs/protocol-v2.md](docs/protocol-v2.md)
- **控制算法**：串级 PID（外环 100Hz 固定 `10ms` `dt`，内环 200Hz 目标 + DWT 实测 `dt`），支持低油门 Idle Gate（迟滞 `1050/1100`）、微分先行、D 项一阶低通、积分分离及混控去饱和
- **安全机制**：上锁 / 解锁 / 失效保护状态机（解锁需保持 1.5s，手动上锁立即生效），遥控 300ms 超时、IMU 50ms 超时，倾角 45° 限油门 / 75° 停机锁死，油门斜率限制，初始化/陀螺标定失败禁止解锁，IWDG 看门狗（约 500ms 名义）
- **电机输出**：4 路 PWM（TIM2 400Hz，`ARR = 999`），油门 `1000~2000` 映射到 `60~999`

## 硬件与外设映射

| 模块 | 接口 / 引脚 | 说明 |
|---|---|---|
| 电机 PWM（M1~M4） | `TIM2 CH1~CH4`（`PA0~PA3`） | 400Hz，`ARR = 999`（`Prescaler = 179`） |
| NRF24L01 | `SPI2`（`PB13/14/15`），`CSN=PB12`，`CE=PA11`，`IRQ=PA12` | 2.4GHz 遥控接收（协议 v2） |
| MPU6050 | 软件 I2C（`SCL=PB6`，`SDA=PB7`） | DMP 姿态 + 陀螺仪原始数据 |
| 调试串口 | `USART1`（`PA9/PA10`，115200） | `printf` 重定向输出，10Hz 遥测 |
| 调度定时器 | `TIM1`（1kHz 更新中断） | 多速率调度节拍（`bsp_time`） |
| 预留串口 | `USART3`（`PB10/PB11`） | 预留扩展（日志 / 伴随计算机联动） |

## 目录结构

| 路径 | 说明 |
|---|---|
| `BSP/` | 硬件封装：`bsp_imu`（含陀螺标定）、`bsp_rc`、`bsp_motor`、`bsp_time`（TIM1 1kHz 节拍 + DWT）、`bsp_watchdog`（IWDG），是 App 与驱动之间的唯一入口 |
| `Algo/` | 纯算法，不依赖 HAL：`pid`、`mixer`、`gyro_cal` |
| `App/` | 应用逻辑，不依赖 HAL：`fc_ctrl`、`fc_state`、`fc_telemetry`、`rc_parser`、`rc_map`、`scheduler`、`fc_config`；层间以 `imu_data_t` / `rc_input_t` / `ctrl_out_t` 结构体传参 |
| `Core/` | CubeMX 生成的外设初始化与 `main.c`；`main.c` 只做初始化和主循环调度，不直接碰 NRF/DMP/TIM2 细节 |
| `Drivers_Custom/` | 自有驱动：`nrf24l01/`、`mpu6050/`（含软件 I2C） |
| `ThirdParty/invensense/` | InvenSense DMP 第三方驱动，许可说明见该目录 README |
| `Drivers/` | ST HAL 与 CMSIS |
| `MDK-ARM/` | Keil MDK 工程 `flydragon.uvprojx` 与启动文件 |
| `tests/` | 宿主机单元测试、混控 property 检查、重构前行为回放 |
| `tools/` | 工程工具：`check_project.py`（一致性检查）、`rc_frame.py`（协议 v2 测试帧编码） |
| `docs/` | 重构路线、分阶段验收与协议 v2 规格 |
| `flydragon.ioc` | STM32CubeMX 工程文件 |

## 宿主机测试

需要 CMake 和 C 编译器，不需要飞控板：

```sh
make test
make check
```

当前验收（宿主机实测）：

- `test_app`：56 个单元测试通过，覆盖 PID、摇杆映射、协议 v2 解析与单比特翻转穷举、混控、解锁状态机、控制保护、遥测格式化、调度器速率/丢弃、Idle Gate、故障禁止解锁和陀螺标定
- 混控 property 检查：758,131 组油门与三轴输出组合，四路输出全部在 `[0, 999]`
- `baseline_replay`：560 tick 行为回放与重构前基线 `a7dd2b6` 逐拍一致，包含解锁、姿态响应、倾角保护、失效保护、PID 在线更新和遥控超时
- `make check`：校验 `flydragon.ioc` 与 `Core/Src/tim.c` 的 `TIM2.Prescaler=179` 同步、Keil 路径存在、Makefile 与 Keil 的 43 个 C 源文件一致且无过期头文件引用

## 固件编译

ARM gcc 构建需要 `arm-none-eabi-gcc`：

```sh
make
make size
```

产物在 `build/firmware/`：`flydragon.elf`、`flydragon.bin`、`flydragon.hex` 和链接 map。自有代码使用 `-Wall -Wextra -Werror`；HAL/CMSIS/InvenSense 第三方警告单独隔离。CI 会运行项目一致性检查、宿主机测试和 ARM gcc 构建。

当前 ARM gcc 构建占用（`arm-none-eabi-size`，STM32F103C8T6 为 64KB Flash / 20KB RAM）：

- `text`: 40,920 B，`data`: 168 B，`bss`: 2,880 B
- 合计 Flash ≈ 40.1 KB（41,088 B），RAM ≈ 3.0 KB（3,048 B）

Keil MDK 仍可打开 `MDK-ARM/flydragon.uvprojx`（器件 STM32F103C8，ARMCC V5）编译。当前无可用板子，Keil 实际构建和实机时序尚未验证。

## 架构演进方向（Roadmap）

1. **分层解耦**：`BSP/` / `Algo/` / `App/` 分层已落地（阶段 2B），后续新功能按层归位，不再往 `main.c` 堆逻辑。
2. **确定性多速率调度**：已落地（阶段 3）。TIM1 1kHz 节拍，200Hz 内环+混控 / 100Hz 外环与安全仲裁 / 50Hz 遥控 / 10Hz 遥测；过期任务丢弃不补跑并计 deadline miss。200Hz 为调度目标，实机 WCET 未测。
3. **纵深安全加固**：已落地（阶段 3）。低油门 Idle Gate（固定怠速、积分冻结、迟滞 1050/1100）、IWDG 约 500ms 名义（控制任务推进才喂狗）、初始化/陀螺标定失败禁止解锁；解锁持续确认 1.5s，上锁立即生效。
4. **协议规范化**：已落地（阶段 4）。32 字节帧：magic、序号、四通道、开关位、分轴调参、CRC16-CCITT；通道范围收紧到 900..2100，旧 33 字节帧不再接受，发射端需同步升级。规格见 [docs/protocol-v2.md](docs/protocol-v2.md)。
5. **工程化与单测**：`arm-none-eabi-gcc` Makefile、CI 和宿主机单元测试已落地，后续随调度、安全和协议阶段继续扩展用例。

## 文档与注意事项

- [docs/重构升级方案.md](docs/重构升级方案.md)：路线 A 分阶段计划、已确认约束和后续验收
- [docs/protocol-v2.md](docs/protocol-v2.md)：无线协议 v2 帧格式与发射端实现说明
- [项目分析与优化方案.md](项目分析与优化方案.md)：历史问题分析与逐文件复核记录，旧路径和行号不代表当前代码
- **解锁 / 上锁动作**：油门最低 + 偏航最左保持 1.5s 解锁；油门最低 + 偏航最右手动上锁。
- **已知待改进项**：10Hz 遥测当前通过阻塞式 `printf`（USART1，115200）输出，发满 128 字节可能占用 ~11ms；手动上锁当前无持续时间防抖；`TIM1` 200Hz 实机 WCET 与 Keil 构建待有板后验证。
- 主循环由 TIM1 1kHz 节拍调度（200/100/50/10Hz），内环 `dt` 由 DWT 周期计数器实测；外环使用固定 `10ms` `dt`。
- 控制参数默认值、混控符号、解锁手势、保护阈值和 PWM 频率在重构中保持不变；`flydragon.ioc` 与 `Core/Src/tim.c` 的 `TIM2.Prescaler=179` 已同步并由 `make check` 自动校验。
