# doog_can

Python 通信库，协议与 `reference_examples/flow_driver`（Rust 实机验证版）对齐。

## 安装

```bash
uv sync
```

## 命令帧（0x100 + node_id）

| 值 | 名称 | 参数 | 说明 |
|----|------|------|------|
| 0x01 | TARGET_SPEED | i16, ×10 | 目标速度 rad/s |
| 0x02 | OPENLOOP_VOLTAGE | i16, ×100 | 开环电压 V |
| 0x03 | SWITCH_MODELS | u8, 0-6 | 模式切换 |
| 0x04 | SET_DIRECTION | u8, 0-1 | 旋转方向 |
| 0x05 | TARGET_TORQUE | i16, ×100 | 目标转矩 N·m |
| 0x06 | TARGET_STATE | i32, ×10000 | 目标位置 rad |
| 0x07 | KEEPALIVE | - | 保活心跳 |
| 0x08 | ASKSTATUS | - | 请求状态反馈 |
| 0x09 | SET_NODE_NUMBER | u8 | 重设节点号 |
| 0x0A | GENERAL_PARAMETERS | u8 opcode + u16 参数号 + f32 值 | 参数读写 |

## 反馈帧

| 帧 ID | 内容 | 解析入口 |
|-------|------|----------|
| 0x200 + node_id | 状态反馈 | `StatusReport` / `decode_frame` |
| 0x300 + node_id | 故障详情 | `FaultReport` / `decode_faultcode` |
| 0x400 + node_id | 参数响应 | `ParameterResponse` / `decode_parameter_response` |

## 参数访问

```python
from doog_can import Motor, ParamId

motor.write_param(ParamId.SPEED_LOOP_KP, 0.1)   # 写暂存值
motor.submit()                                  # 提交生效
motor.save()                                    # 写入 flash

resp = motor.read_param(ParamId.SPEED_LOOP_KP, timeout=1.0)  # 读有效值
if resp is not None and resp.error_code == 0:
    print(resp.value)
```

## 示例

```bash
uv run example/test_move.py
```
