# FlowDrive CAN 操作帧速查

经典 CAN 标准帧，1 Mbps，节点号 `node` = 1..12。多字节字段一律**小端**（低字节先发），有符号数用补码。
所有示例按 `node = 1` 计算；换成其他节点时，把 ID 中的 `+1` 换成实际节点号即可。

> **DLC 必须精确匹配。** 除参数事务外，命令帧 DLC 多了少了都会静默丢弃并累加 `fdcan_cmd_reject_count`，
> 不能把短帧补 0 到 8 字节（例如 `SET_POSITION` 只能发 5 字节，发 8 字节会被拒）。

## CAN ID 分配

| 方向 | 用途 | ID | 说明 |
|---|---|---|---|
| 发 | 预留广播 | `0x080` | 收到后忽略，不执行动作、不刷新通信存活 |
| 发 | 通用命令 | `0x100 + node` | byte0 = 命令码 |
| 发 | MIT 数据 | `0x110 + node` | 8 字节全为数据，无命令码 |
| 收 | 快状态 | `0x200 + node` | `GET_STATUS` 响应 |
| 收 | 慢状态 | `0x280 + node` | 有故障时的 `GET_STATUS` 附带响应 |
| 收 | 故障事件 | `0x300 + node` | 新故障/新增故障位时主动上报，失败限速 100 ms 重试 |
| 收 | 参数响应 | `0x400 + node` | `SET_PARAM` 响应 |
| 收 | 信息响应 | `0x480 + node` | `GET_INFO` 响应 |
| 收 | 启动诊断 | `0x500 + node` | `GET_BOOT_DIAG` 响应 |
| 收 | 升级入口响应 | `0x580 + node` | `ENTER_BOOTLOADER` 被拒绝时 |

---

# 一、上位机发送帧

## 1. 命令帧 `0x100 + node`

byte0 为命令码；以下 `0x101` 表示 `node = 1` 时的 ID。

| 值 | 命令 | 值 | 命令 |
|---|---|---|---|
| `0x01` | SET_MODE | `0x07` | GET_STATUS |
| `0x02` | SET_SPEED | `0x08` | SET_PARAM |
| `0x03` | SET_POSITION | `0x09` | GET_INFO |
| `0x04` | SET_ESTOP | `0x0A` | GET_BOOT_DIAG |
| `0x05` | SET_NODE_ID | `0x0B` | ENTER_BOOTLOADER |
| `0x06` | CLEAR_FAULT | | |

### 1.1 运动控制

| 操作 | CAN ID / DLC | 帧数据 |
|---|---|---|
| 设置模式 = IDLE(0) | `0x101` / 2 | `01 00` |
| 设置模式 = 速度(1) | `0x101` / 2 | `01 01` |
| 设置模式 = 位置(2) | `0x101` / 2 | `01 02` |
| 设置模式 = MIT(3) | `0x101` / 2 | `01 03` |
| 设置目标速度 +10.0 rad/s（输出侧） | `0x101` / 3 | `02 64 00` |
| 设置目标速度 -5.0 rad/s（输出侧） | `0x101` / 3 | `02 CE FF` |
| 设置目标速度 0 rad/s | `0x101` / 3 | `02 00 00` |
| 设置目标位置 0 rad | `0x101` / 5 | `03 00 00 00 00` |
| 设置目标位置 1.5 rad | `0x101` / 5 | `03 98 3A 00 00` |
| 设置目标位置 -1.5 rad | `0x101` / 5 | `03 68 C5 FF FF` |
| 设置目标位置 3.0 rad | `0x101` / 5 | `03 30 75 00 00` |

- 速度编码：int16，`0.1 rad/s`，输出侧；驱动内部乘减速比 12.5 后按 ±200 rad/s（电机轴）夹限，即输出侧上限 ±16 rad/s。
- 位置编码：int32，`0.0001 rad`，输出侧；按软限位夹限（默认 ±3.14159 rad）。

### 1.2 急停 / 故障 / 节点号

急停动作编码：0 = DAMP（阻尼）、1 = COAST（自由停车）、2 = BRAKE（制动）。

| 操作 | CAN ID / DLC | 帧数据 |
|---|---|---|
| 急停，动作 = 阻尼(0) | `0x101` / 2 | `04 00` |
| 急停，动作 = 自由停车(1) | `0x101` / 2 | `04 01` |
| 急停，动作 = 制动(2) | `0x101` / 2 | `04 02` |
| 清除故障（仅 DAMPING 且 recover_ready） | `0x101` / 1 | `06` |
| 设置节点号为 5 | `0x101` / 2 | `05 05` |
| 设置节点号为 12 | `0x101` / 2 | `05 0C` |

### 1.3 查询 / 升级入口

| 操作 | CAN ID / DLC | 帧数据 |
|---|---|---|
| 查询状态（返回快帧，有故障再附慢帧） | `0x101` / 1 | `07` |
| 查询信息（返回 `0x480+node`） | `0x101` / 1 | `09` |
| 查询启动诊断（返回 `0x500+node`） | `0x101` / 1 | `0A` |
| 进入 Bootloader | `0x101` / 5 | `0B 46 4C 55 50` |
| 预留广播（被忽略） | `0x080` / 1..8 | 任意数据，如 `00 00 00 00 00 00 00 00` |

进入 Bootloader，**不发送成功应答**；拒绝时回 `0x580+node`。

## 2. MIT 数据帧 `0x110 + node`

DLC 固定 8，8 字节按 LSB 起拼成 `uint64`，无命令码。

| 位 | 字段 | 编码 | 可编码范围 |
|---|---|---|---|
| 0..15 | `q_des` | int16，0.00125 rad（电机轴） | -40.96 .. 40.95875 rad |
| 16..27 | `v_des` | int12，0.1 rad/s（电机轴） | -204.8 .. 204.7 rad/s |
| 28..39 | `kp` | uint12，0.001 Nm/rad（电机轴） | 0 .. 4.095 Nm/rad |
| 40..51 | `kd` | uint12，0.0001 Nm·s/rad（电机轴） | 0 .. 0.4095 Nm·s/rad |
| 52..63 | `tau_ff` | int12，0.001 Nm（电机轴） | -2.048 .. 2.047 Nm |

| 操作 | CAN ID / DLC | 帧数据 |
|---|---|---|
| MIT 全零（q=0, v=0, kp=0, kd=0, tau=0） | `0x111` / 8 | `00 00 00 00 00 00 00 00` |
| MIT q=12.5 rad、v=0、kp=0.64、kd=0.128、tau=0 | `0x111` / 8 | `10 27 00 00 28 00 05 00` |
| MIT q=-12.5 rad、v=-10 rad/s、kp=0.64、kd=0.128、tau=-1.2 Nm | `0x111` / 8 | `F0 D8 9C 0F 28 00 05 B5` |

- 字段是**电机轴**坐标：输出端 1 rad → 电机轴 12.5 rad；`kp_motor = kp_out / 12.5²`，`kd_motor = kd_out / 12.5²`，`tau_motor = tau_out / 12.5`。

## 3. 参数事务请求 `0x100 + node`，命令码 `0x08`

命令格式：byte0 `08`、byte1 操作码、byte2..3 参数 ID（LE）、byte4..7 值（F32/U32，LE）。

| 操作码 | 含义 | 要求 |
|---|---|---|
| `0x00` | GET_ACTIVE 读活动镜像 | DLC ≥ 4 |
| `0x01` | GET_STAGE 读暂存镜像 | DLC ≥ 4 |
| `0x02` | WRITE 只改暂存值 | DLC = 8 |
| `0x03` | COMMIT 校验并发布 | 参数 ID 必须为 0 |
| `0x04` | SAVE 落盘 | 参数 ID 必须为 0，且 IDLE、无 pending |

### 3.1 可查询 / 可修改的参数 ID

| 参数 | ID | 类型 | 范围 | CAN 查询 | CAN 写 |
|---|---|---|---|---|---|
| `pos_error_limit` | `0x0101` | F32 | 0.0001..6.28319 rad | 可 | 可 |
| `soft_limit_min` | `0x0102` | F32 | -3.141593..3.141593 rad | 可 | 可 |
| `soft_limit_max` | `0x0103` | F32 | -3.141593..3.141593 rad | 可 | 可 |
| `ff_vel_gain` | `0x0104` | F32 | 0..2 | 可 | 可 |
| `ff_inertia` | `0x0105` | F32 | 0..100 kg·m² | 可 | 可 |
| `ff_viscosity` | `0x0106` | F32 | 0..100 Nm·s/rad | 可 | 可 |
| `kp_pos` | `0x0107` | F32 | 0..1000 | 可 | 可 |
| `ki_pos` | `0x0108` | F32 | 0..10000 | 可 | 可 |
| `kd_pos` | `0x0109` | F32 | 0..1000 | 可 | 可 |
| `pos_err_timeout_ms` | `0x010A` | U32 | 1..60000 ms | 可 | 可 |
| `soft_limit_timeout_ms` | `0x010B` | U32 | 1..60000 ms | 可 | 可 |
| `foc_speed_ramp_rate` | `0x010C` | F32 | 0.001..10000 rad/s² | 可 | 可 |
| `node_id` | `0x0100` | U32 | 1..12 | 可 | 不可（用 `0x05`） |
| `ia_gain` | `0x010D` | F32 | 0.5..1.5 | 可 | 不可（标定） |
| `ib_gain` | `0x010E` | F32 | 0.5..1.5 | 可 | 不可（标定） |
| `vbus_gain` | `0x0110` | F32 | 0.5..1.5 | 可 | 不可（标定） |
| `ntc_r25_cal` | `0x0111` | F32 | 1000..100000 Ω | 可 | 不可（标定） |
| `encoder_offset` | `0x0112` | F32 | 0..6.28319 rad | 可 | 不可（标定） |
| `encoder_direction` | `0x0113` | F32 | ±1.0 | 可 | 不可（标定） |

### 3.2 请求帧示例

| 操作 | CAN ID / DLC | 帧数据 |
|---|---|---|
| 读活动值 `pos_error_limit`(0x0101) | `0x101` / 4 | `08 00 01 01` |
| 读暂存值 `kp_pos`(0x0107) | `0x101` / 4 | `08 01 07 01` |
| 写 `kp_pos` = 20.0 | `0x101` / 8 | `08 02 07 01 00 00 A0 41` |
| 写 `foc_speed_ramp_rate`(0x010C) = 80.0 | `0x101` / 8 | `08 02 0C 01 00 00 A0 42` |
| 写 `pos_error_limit` = 0.05 | `0x101` / 8 | `08 02 01 01 CD CC 4C 3D` |
| 写 `node_id`(0x0100) = 5（无 NODE 令牌，必失败） | `0x101` / 8 | `08 02 00 01 05 00 00 00` |
| 写 `pos_error_limit` = 7.0（越界，必失败） | `0x101` / 8 | `08 02 01 01 00 00 E0 40` |
| 提交 | `0x101` / 4 | `08 03 00 00` |
| 保存到 Flash | `0x101` / 4 | `08 04 00 00` |

---

# 二、上位机接收帧

## 4. 快状态 `0x200 + node`（DLC 8）

byte0 安全状态、byte1 运动模式、byte2..3 输出侧位置（0.001 rad）、byte4..5 输出侧速度（0.01 rad/s）、byte6..7 输出侧估算力矩（0.01 Nm）。

| 安全状态 | byte0 | 运动模式 | byte1 |
|---|---|---|---|
| READY | 0 | IDLE | 0 |
| DAMPING | 1 | SPEED | 1 |
| FAULT | 2 | POSITION | 2 |
| RECOVERING | 3 | MIT | 3 |

| 操作 | CAN ID / DLC | 帧数据 |
|---|---|---|
| READY + IDLE，位置/速度/力矩均为 0 | `0x201` / 8 | `00 00 00 00 00 00 00 00` |
| READY + POSITION，位置 1.000 rad、速度 0.50 rad/s、力矩 1.25 Nm | `0x201` / 8 | `00 02 E8 03 32 00 7D 00` |
| DAMPING + SPEED，位置 0、速度 0、力矩 0 | `0x201` / 8 | `01 01 00 00 00 00 00 00` |

位置反馈无效时位置字段恒为 0。

## 5. 慢状态 `0x280 + node`（DLC 8）

byte0..1 母线电压（0.01 V）、byte2..3 线圈温度（0.1 ℃）、byte4 `fault_code`、byte5..6 `fault_mask`、byte7 标志位。

byte7：bit0 `recover_ready`、bit1 位置反馈有效、bit2 降额生效、bit3 保留、bit4..5 实际安全动作（0 DAMP / 1 COAST / 2 BRAKE）、bit6..7 保留。

| 操作 | CAN ID / DLC | 帧数据 |
|---|---|---|
| 母线 24.00 V、45.3 ℃、无故障、recover_ready + 反馈有效 | `0x281` / 8 | `60 09 C5 01 00 00 00 03` |
| 母线 23.50 V、52.0 ℃、OVERTEMP(4)、掩码 bit4、recover_ready + 反馈有效 + 降额生效、动作 DAMP | `0x281` / 8 | `2E 09 08 02 04 10 00 07` |

`fault_mask` 的 bit n 对应故障码 n（`FAULT_MASK_BIT(code) = 1 << code`）；byte7 的 bit4..5 动作编码同 §1.2 的急停动作（0 DAMP / 1 COAST / 2 BRAKE）。

| 码 | 故障 | 码 | 故障 |
|---|---|---|---|
| 0 | NONE | 7 | OVERSPEED |
| 1 | HARDWARE | 8 | PHASE_OC |
| 2 | STALL | 9 | I2T |
| 3 | ENCODER_STALL | 10 | POS_ERROR |
| 4 | OVERTEMP | 11 | SOFT_LIMIT |
| 5 | OVERVOLT | 12 | COMM_TIMEOUT |
| 6 | UNDERVOLT | 13 | TARGET_TIMEOUT |

## 6. 故障事件上报 `0x300 + node`（DLC 8）

byte0 `fault_code`、byte1 标志（bit0 非 READY、bit1 DRV8353 状态有效）、byte2..3 `fault_mask`、byte4..5 STATUS1、byte6..7 STATUS2。

| 操作 | CAN ID / DLC | 帧数据 |
|---|---|---|
| HARDWARE(1)，非 READY，掩码 bit1，STATUS1=0x0040 | `0x301` / 8 | `01 03 02 00 40 00 00 00` |
| OVERTEMP(4)，非 READY，掩码 bit4，无 STATUS | `0x301` / 8 | `04 01 10 00 00 00 00 00` |

`fault_code` / `fault_mask` 编码见 §6。

## 7. 参数响应 `0x400 + node`（DLC 8）

格式：`[op|0x80, param_error_t, id_lo, id_hi, value(4B)]`。请求帧见 §3。

响应 byte1 的 `param_error_t`：

| 值 | 含义 | 值 | 含义 |
|---|---|---|---|
| 0 | OK | 7 | NOT_INIT |
| 1 | ARG | 8 | NOT_IDLE |
| 2 | UNKNOWN_ID | 9 | PENDING |
| 3 | ACCESS | 10 | FLASH |
| 4 | TYPE | 11 | APPLY |
| 5 | RANGE | 12 | STATE |
| 6 | VALIDATE | | |

| 操作 | CAN ID / DLC | 帧数据 |
|---|---|---|
| 读 `pos_error_limit` 成功，值 0.05 | `0x401` / 8 | `80 00 01 01 CD CC 4C 3D` |
| 读暂存 `kp_pos` 成功，值 20.0 | `0x401` / 8 | `81 00 07 01 00 00 A0 41` |
| 写 `kp_pos` = 20.0 成功 | `0x401` / 8 | `82 00 07 01 00 00 A0 41` |
| 写 `node_id` 失败：无令牌（ACCESS=3） | `0x401` / 8 | `82 03 00 01 00 00 00 00` |
| 写 `pos_error_limit` 失败：越界（RANGE=5） | `0x401` / 8 | `82 05 01 01 00 00 00 00` |
| 提交成功 | `0x401` / 8 | `83 00 00 00 00 00 00 00` |
| 提交失败：运行态回读失配（APPLY=11），value = 分组失败位图 | `0x401` / 8 | `83 0B 00 00 10 00 00 00` |
| 保存成功 | `0x401` / 8 | `84 00 00 00 00 00 00 00` |
| 保存失败：非 IDLE（NOT_IDLE=8） | `0x401` / 8 | `84 08 00 00 00 00 00 00` |

## 8. 信息响应 `0x480 + node`（DLC 8）

byte0 节点号、byte1 恒 0、byte2 固件主版本（1）、byte3 硬件版本（1）、byte4 能力位（固定 `0x0F`）、byte5 协议版本（`0x01`）、byte6..7 保留。

| 操作 | CAN ID / DLC | 帧数据 |
|---|---|---|
| 节点 1 的信息响应 | `0x481` / 8 | `01 00 01 01 0F 01 00 00` |
| 节点 5 的信息响应 | `0x485` / 8 | `05 00 01 01 0F 01 00 00` |

## 9. 启动诊断 `0x500 + node`（DLC 8）

byte0 诊断码、byte1 永久锁定标志、byte2 `motor_ready`、byte3 保留（0）、byte4..7 detail（u32 LE）。

| 操作 | CAN ID / DLC | 帧数据 |
|---|---|---|
| 本次上电自检通过、未锁定、motor_ready=1、detail=0 | `0x501` / 8 | `00 00 01 00 00 00 00 00` |
| 参数应用失败（PARAM_APPLY），detail=分组失败位图 `0x00000010` | `0x501` / 8 | `01 01 00 00 10 00 00 00` |
| 驱动器自检失败（DRV_SELF_CHECK，不锁定），detail=SC 位图 `0x00000002` | `0x501` / 8 | `07 00 01 00 02 00 00 00` |
| 无母线（UNDERVOLTAGE，不锁定），detail=0 | `0x501` / 8 | `06 00 01 00 00 00 00 00` |

| 码 | 含义 | detail 含义 |
|---|---|---|
| 0 | OK | 0 |
| 1 | PARAM_APPLY | 分组失败位图 |
| 2 | TIM1_START | HAL_StatusTypeDef |
| 3 | ADC1_CALIBRATION | HAL_StatusTypeDef |
| 4 | ADC2_CALIBRATION | HAL_StatusTypeDef |
| 5 | SENSE_INIT | 低字节 sense_init_result_t，次字节 HAL 状态 |
| 6 | UNDERVOLTAGE | 0 |
| 7 | DRV_SELF_CHECK | DRV8353_SC_* 位图 |

诊断是本次上电历史，故障恢复后不清除。

## 10. 升级入口拒绝 `0x580 + node`（DLC 8）

byte0 = `0x0B`，byte1 = 拒绝原因（1 状态不满足 / 2 备份寄存器写入失败），byte2..7 = 0。

| 操作 | CAN ID / DLC | 帧数据 |
|---|---|---|
| 状态不满足，拒绝进入 Bootloader | `0x581` / 8 | `0B 01 00 00 00 00 00 00` |
| 备份寄存器写入失败 | `0x581` / 8 | `0B 02 00 00 00 00 00 00` |
