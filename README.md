# doog_can

FlowDrive 电机的 Python 通信库。协议与 `CAN帧全解.md` 一一对应：经典 CAN 标准帧，
1 Mbps，节点号 1..12，多字节字段小端，有符号数补码。

- 命令组包：`SET_MODE` / `SET_SPEED` / `SET_POSITION` / `SET_ESTOP` / `SET_NODE_ID` /
  `CLEAR_FAULT` / `GET_STATUS` / `SET_PARAM` / `GET_INFO` / `GET_BOOT_DIAG` /
  `ENTER_BOOTLOADER`，以及 MIT 数据帧
- 回读解码：快状态、慢状态、故障事件、参数响应、信息响应、启动诊断、升级拒绝
- 收发线程 + 保活心跳 + 参数事务封装（写暂存 → 提交 → 落盘 → 回读）
- 每个文档示例都有一条字节级测试（`tests/`）

> **DLC 必须精确匹配。** 命令帧长度错了会被固件静默丢弃并累加
> `fdcan_cmd_reject_count`，例如 `SET_POSITION` 只能 5 字节，补 0 到 8 字节会被拒。
> 本库所有组包函数都返回精确长度，不会补齐。

## 安装

```bash
uv sync
```

## 快速开始

```python
import queue
import doog_can as dc

bus = dc.can_init("can0")
tx = dc.Transmit_Threading(bus)
rx = dc.Receive_Threading(bus)
ka = dc.KeepAlive(1, 6, tx)          # 心跳 = GET_STATUS(0x07)，刷新固件看门狗
tx.my_start(); rx.my_start(); ka.start()

motor = dc.Motor(
    tx.messages, rx.msg_dict, rx.fault_msg_dict, 1, rx.param_resp_dict,
    slow_msg_dict=rx.slow_msg_dict, info_dict=rx.info_dict,
    boot_diag_dict=rx.boot_diag_dict, bootloader_dict=rx.bootloader_dict,
)

motor.send_mode_cmd(dc.Mode.POSITION)   # 01 02
motor.send_position_cmd(1.5)            # 03 98 3A 00 00
status = motor.get_status(timeout=0.5)
print(status.position, status.velocity, status.torque)

ka.stop(); tx.my_stop(); rx.my_stop(); bus.shutdown()
```

## 帧 ID

| 方向 | 用途 | ID | 解码入口 |
|---|---|---|---|
| 发 | 预留广播（被忽略，不刷心跳） | `0x080` | — |
| 发 | 通用命令 | `0x100 + n` | — |
| 发 | MIT 数据 | `0x110 + n` | — |
| 收 | 快状态 | `0x200 + n` | `decode_fast_status` |
| 收 | 慢状态（有故障时附带） | `0x280 + n` | `decode_slow_status` |
| 收 | 故障事件 | `0x300 + n` | `decode_fault` |
| 收 | 参数响应 | `0x400 + n` | `decode_parameter_response` |
| 收 | 信息响应 | `0x480 + n` | `decode_info` |
| 收 | 启动诊断 | `0x500 + n` | `decode_boot_diag` |
| 收 | 升级入口拒绝 | `0x580 + n` | `decode_bootloader_reject` |

`decode_by_frame_id(frame_id, data)` 会按 ID 自动选解码器。

## 命令帧

| 值 | 命令 | DLC | 载荷 | Motor 接口 |
|---|---|---|---|---|
| `0x01` | SET_MODE | 2 | `mode` 0 IDLE / 1 SPEED / 2 POSITION / 3 MIT | `send_mode_cmd` |
| `0x02` | SET_SPEED | 3 | `i16` 0.1 rad/s，输出侧，固件夹限 ±16 rad/s | `send_speed_cmd` |
| `0x03` | SET_POSITION | 5 | `i32` 0.0001 rad，输出侧，按软限位夹限 | `send_position_cmd` |
| `0x04` | SET_ESTOP | 2 | 0 DAMP / 1 COAST / 2 BRAKE | `send_estop_cmd` |
| `0x05` | SET_NODE_ID | 2 | 新节点号 1..12 | `send_set_node_id_cmd` |
| `0x06` | CLEAR_FAULT | 1 | 空，仅 DAMPING + recover_ready | `send_clear_fault_cmd` |
| `0x07` | GET_STATUS | 1 | 空，回快状态（有故障再附慢状态） | `send_get_status_cmd` |
| `0x08` | SET_PARAM | 4 / 8 | 参数事务，见下 | `send_param_cmd` |
| `0x09` | GET_INFO | 1 | 空 | `send_get_info_cmd` |
| `0x0A` | GET_BOOT_DIAG | 1 | 空 | `send_get_boot_diag_cmd` |
| `0x0B` | ENTER_BOOTLOADER | 5 | `46 4C 55 50`（"FLUP"），成功不应答 | `send_enter_bootloader_cmd` |

MIT 帧（`0x110 + n`，DLC 8）把 8 字节当一个小端 `uint64`，字段在**电机轴**上：

| 位 | 字段 | 类型 | LSB | 范围 |
|---|---|---|---|---|
| 0..15 | `q_des` | int16 | 0.00125 rad | -40.96 .. 40.95875 |
| 16..27 | `v_des` | int12 | 0.1 rad/s | -204.8 .. 204.7 |
| 28..39 | `kp` | uint12 | 0.001 Nm/rad | 0 .. 4.095 |
| 40..51 | `kd` | uint12 | 0.0001 Nm·s/rad | 0 .. 0.4095 |
| 52..63 | `tau_ff` | int12 | 0.001 Nm | -2.048 .. 2.047 |

输出侧换算用 `output_to_motor_axis()` / `motor_to_output_axis()`
（`q`、`v`、`tau` 乘/除 12.5，`kp`、`kd` 乘/除 12.5²）。

## 参数事务

请求 `08 <op> <id_lo> <id_hi> [value]`，响应 `0x400 + n`：
`[op|0x80, error, id_lo, id_hi, value]`。

| 操作码 | 含义 | DLC | 说明 |
|---|---|---|---|
| `0x00` | GET_ACTIVE | ≥4 | 读活动镜像 |
| `0x01` | GET_STAGE | ≥4 | 读暂存镜像 |
| `0x02` | WRITE | 8 | 只改暂存值 |
| `0x03` | COMMIT | 4 | 参数 ID 必须为 0 |
| `0x04` | SAVE | 4 | 参数 ID 必须为 0，且 IDLE、无 pending |

```python
from doog_can import ParamId

motor.write_param(ParamId.KP_POS, 20.0)   # 本地先按文档校验访问权限和范围
motor.commit()
motor.save()

resp = motor.read_param(ParamId.KP_POS, timeout=0.5)
print(resp.value, resp.error_code)
```

`write_param` 默认 `validate=True`：只读参数（`node_id`、标定项）和越界值会直接抛
`ValueError`，不会发到总线上。想复现固件的 ACCESS/RANGE 拒绝时传 `validate=False`。

参数表（`ParamId`）：

| 参数 | ID | 类型 | 范围 | CAN 写 |
|---|---|---|---|---|
| `node_id` | `0x0100` | U32 | 1..12 | 否（用 `0x05`） |
| `pos_error_limit` | `0x0101` | F32 | 0.0001..6.28319 rad | 是 |
| `soft_limit_min` / `soft_limit_max` | `0x0102` / `0x0103` | F32 | ±3.141593 rad | 是 |
| `ff_vel_gain` | `0x0104` | F32 | 0..2 | 是 |
| `ff_inertia` | `0x0105` | F32 | 0..100 kg·m² | 是 |
| `ff_viscosity` | `0x0106` | F32 | 0..100 Nm·s/rad | 是 |
| `kp_pos` / `ki_pos` / `kd_pos` | `0x0107` / `0x0108` / `0x0109` | F32 | 0..1000 / 0..10000 / 0..1000 | 是 |
| `pos_err_timeout_ms` | `0x010A` | U32 | 1..60000 ms | 是 |
| `soft_limit_timeout_ms` | `0x010B` | U32 | 1..60000 ms | 是 |
| `foc_speed_ramp_rate` | `0x010C` | F32 | 0.001..10000 rad/s² | 是 |
| `ia_gain` / `ib_gain` / `vbus_gain` | `0x010D` / `0x010E` / `0x0110` | F32 | 0.5..1.5 | 否（标定） |
| `ntc_r25_cal` | `0x0111` | F32 | 1000..100000 Ω | 否（标定） |
| `encoder_offset` / `encoder_direction` | `0x0112` / `0x0113` | F32 | 0..6.28319 / ±1.0 | 否（标定） |

`PARAM_SPECS` / `param_spec(id)` 可直接查表，`check_param_value(id, value)` 单独做校验。

## 回读

```python
status = motor.get_status()          # 快状态：safety / mode / position / velocity / torque
slow   = motor.get_slow_status()     # 慢状态：vbus / temperature / fault_code / fault_mask / flags
fault  = motor.recv_fault()          # 故障事件：0x300 + n，主动上报
info   = motor.get_info()            # 固件/硬件/协议版本、能力位
diag   = motor.get_boot_diag()       # 本次上电诊断
```

故障码 `0..13`：`NONE`、`HARDWARE`、`STALL`、`ENCODER_STALL`、`OVERTEMP`、`OVERVOLT`、
`UNDERVOLT`、`OVERSPEED`、`PHASE_OC`、`I2T`、`POS_ERROR`、`SOFT_LIMIT`、`COMM_TIMEOUT`、
`TARGET_TIMEOUT`；`fault_mask` 的 bit n 对应故障码 n。

### 队列容量

`Receive_Threading` 为每类帧建了按节点的队列：快状态只留最新一帧（周期性数据），
故障事件和参数响应最多排 100 条，慢状态/信息/诊断/升级拒绝留少量。构造 `Motor` 时
传 `None` 的队列，对应的 `recv_*` 就返回 `None`，不需要的帧不必接。

## 测试

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run pytest -v
# 或
.venv/bin/python -m pytest
```

`tests/test_doc_examples.py` 把 `CAN帧全解.md` 里每一行示例字节都断言了一遍；
`tests/test_protocol.py` 覆盖 DLC、范围校验、帧路由和 `Motor` 组包。

## 示例

```bash
uv run example/test_move1_1.py      # 单机位置模式往返
uv run example/test_move_all1_12.py # 12 台同步插值
uv run example/test_move_all2_12.py # 12 台慢速插值 + 故障回收
uv run example/fix_param_12.py      # 批量写参数并回读
uv run example/rename_id.py         # 改节点号
```

上机前确认总线：`make can_up CAN=can0`。

## 与 0.3.x 的区别

0.3.x 对的是更老的一版固件（`0x01` 是速度、`0x03` 是模式、`0x06` 是位置、`0x0A` 是参数，
参数表为速度环 / 电流环那一套）。0.4 起按 `CAN帧全解.md` 重写：命令码、参数表、快状态
布局、故障帧标志位全部换了，旧名字不再保留。迁移时对照上面的命令表改调用即可。
