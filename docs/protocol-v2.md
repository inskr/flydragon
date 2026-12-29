# flydragon 无线协议 v2

阶段 4 落地。发射端与飞控同步升级，旧 33 字节帧不再接受。一帧正好是一个
NRF24L01 32 字节 payload，小端序。

## 帧格式

| 偏移 | 长度 | 字段 | 说明 |
|---|---|---|---|
| 0 | 1 | magic | 固定 `0xA5`，标识协议 v2 |
| 1 | 1 | seq | 序号，每帧 +1，256 回绕 |
| 2 | 2 | throttle | uint16，原始通道值 |
| 4 | 2 | roll | uint16 |
| 6 | 2 | pitch | uint16 |
| 8 | 2 | yaw | uint16 |
| 10 | 1 | switches | 开关位，当前保留，飞控只解析不动作 |
| 11 | 1 | tune_axis | 0=无调参，1=rate roll，2=rate pitch，3=rate yaw，4=angle roll，5=angle pitch |
| 12 | 2 | tune Kp | uint16 定点，实际值 = raw / 1000 |
| 14 | 2 | tune Ki | 同上 |
| 16 | 2 | tune Kd | 同上 |
| 18 | 12 | reserved | 必须为 0 |
| 30 | 2 | CRC16 | CRC16-CCITT（poly 0x1021，init 0xFFFF），覆盖字节 0..29，小端存放 |

## 飞控侧校验与策略

- magic 不对、CRC 不符、reserved 非零、tune_axis > 5：整帧拒绝，状态不变。
- 通道接受范围收紧为 900..2100（`FLIGHT_RC_RAW_MIN/MAX`），越界整帧拒绝。
- 调参增益上限 20，超限整帧拒绝。
- 调参只在未解锁时生效，按轴独立应用；Kp 为 0 视为未配置，忽略；
  重复发送相同增益是幂等的，不会重复清 PID 历史。
- 序号用于统计：重复序号计 dup，序号跳变推算丢帧数计 drop。
  遥控超时仍按最后有效帧时间判定（300ms）。

## 发射端实现

- C 参考编码：`App/rc_parser.c` 的 `rc_frame_encode()`，发射端可直接复用。
- Python 参考编码：`tools/rc_frame.py`，可生成测试帧字节。
- 建议发送频率 50Hz，与飞控 50Hz 遥控任务对齐；调参时轮转 tune_axis
  逐轴发送即可，不需要停发通道帧。
