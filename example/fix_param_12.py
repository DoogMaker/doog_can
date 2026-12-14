"""批量写参数示例：写暂存 -> 提交 -> 落盘 -> 回读校验。

参数事务对应 ``CAN帧全解.md`` §3：请求 ``08 <op> <id_lo> <id_hi> [value]``，
响应在 ``0x400 + node``。``SAVE`` 要求电机处于 IDLE 且没有未提交的暂存值。

运行：``uv run example/fix_param_12.py``
"""
import time

import doog_can as dc

# 想改的参数写在这里： (参数 ID, 目标值)。
PARAMS: list[tuple[dc.ParamId, float]] = [
    (dc.ParamId.KP_POS, 100.0),
    (dc.ParamId.KI_POS, 1.5),
    (dc.ParamId.KD_POS, 0.0),
    (dc.ParamId.POS_ERR_TIMEOUT_MS, 2000),
    (dc.ParamId.FOC_SPEED_RAMP_RATE, 80.0),
]


def init_and_start(mycan: str, start_number: int, stop_number: int):
    """打开一条总线，启动收发线程和保活心跳。"""
    bus = dc.can_init(mycan)
    send_threading = dc.Transmit_Threading(bus)
    recv_threading = dc.Receive_Threading(bus)
    keep_alive = dc.KeepAlive(start_number, stop_number, send_threading)
    send_threading.my_start()
    recv_threading.my_start()
    keep_alive.start()
    return bus, keep_alive, send_threading, recv_threading


def make_motor(send_threading, recv_threading, node_id: int) -> dc.Motor:
    """把收线程的全部队列接到一台电机上。"""
    return dc.Motor(
        send_threading.messages,
        recv_threading.msg_dict,
        recv_threading.fault_msg_dict,
        node_id,
        recv_threading.param_resp_dict,
        slow_msg_dict=recv_threading.slow_msg_dict,
        info_dict=recv_threading.info_dict,
        boot_diag_dict=recv_threading.boot_diag_dict,
        bootloader_dict=recv_threading.bootloader_dict,
    )


def apply_param(motor: dc.Motor, param_id: dc.ParamId, value: float) -> None:
    """写一个参数并提交、落盘，然后回读确认。

    ``write_param`` 默认在本地按文档里的访问权限和范围先校验一遍，
    所以 ``node_id`` 这类只读参数会直接抛 ``ValueError`` 而不是发给固件。
    """
    motor.write_param(param_id, value)
    time.sleep(0.02)
    motor.commit()
    time.sleep(0.02)
    motor.save()
    time.sleep(0.02)

    # 清掉 COMMIT / SAVE 的回包，避免和后面的读回混淆。
    while motor.recv_parameter_response(timeout=0.0) is not None:
        pass

    response = motor.read_param(param_id, timeout=0.2)
    if response is None:
        print(f"ID {motor.node_id:2d}: {param_id.name} 无回包")
        return
    ok = response.error_code == dc.ParamErrorCode.OK
    flag = "OK " if ok else "ERR"
    print(
        f"ID {motor.node_id:2d}: {flag} {param_id.name:24s}"
        f" 期望 {value:<10} 实际 {response.value!r} ({response.error_code!r})"
    )


bus1, ka1, tx1, rx1 = init_and_start("can0", 1, 6)
bus2, ka2, tx2, rx2 = init_and_start("can1", 7, 12)

motors: list[dc.Motor] = [make_motor(tx1, rx1, node_id) for node_id in range(1, 7)]
motors += [make_motor(tx2, rx2, node_id) for node_id in range(7, 13)]

try:
    # 写参数不要求 IDLE，但 SAVE 要求 IDLE，所以先回 IDLE。
    for motor in motors:
        motor.send_mode_cmd(dc.Mode.IDLE)
    time.sleep(0.2)

    for param_id, value in PARAMS:
        print(f"== {param_id.name} ==")
        for motor in motors:
            apply_param(motor, param_id, value)

finally:
    for keep_alive in (ka1, ka2):
        keep_alive.stop()
    for send_threading in (tx1, tx2):
        send_threading.my_stop()
    for recv_threading in (rx1, rx2):
        recv_threading.my_stop()
    for bus in (bus1, bus2):
        bus.shutdown()
