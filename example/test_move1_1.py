"""单电机最小示例：位置模式往返运动，最后读一次状态。

协议对应 ``CAN帧全解.md``：

* ``SET_MODE``   ``01 02`` -> 位置模式
* ``SET_POSITION`` ``03 ...`` -> 目标位置（输出侧，0.0001 rad）
* ``GET_STATUS`` ``07`` -> 快状态 ``0x200 + node``

运行：``uv run example/test_move1_1.py``
"""
import time

import doog_can as dc


def init_and_start(can_name: str, start_number: int, stop_number: int):
    """打开总线，启动收发线程和保活心跳。"""
    bus = dc.can_init(can_name)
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


def print_motor(motor: dc.Motor, code) -> None:
    """打印任意一类回读帧。"""
    if isinstance(code, dc.StatusReport):
        print(
            f"ID {motor.node_id}: safety={code.safety} mode={code.mode} "
            f"pos={code.position:.3f} rad vel={code.velocity:.3f} rad/s "
            f"torque={code.torque:.3f} Nm"
        )
    elif isinstance(code, dc.SlowStatusReport):
        print(
            f"ID {motor.node_id}: vbus={code.bus_voltage:.2f} V "
            f"temp={code.temperature:.1f} C fault={code.fault_code} "
            f"mask={code.fault_mask!r} recover_ready={code.recover_ready}"
        )
    elif isinstance(code, dc.FaultReport):
        print(
            f"ID {motor.node_id}: fault={code.fault_code} "
            f"not_ready={code.not_ready} mask={code.mask!r} "
            f"STATUS1={code.STATUS1!r} STATUS2={code.STATUS2!r}"
        )
    elif isinstance(code, dc.ParameterResponse):
        print(
            f"ID {motor.node_id}: opcode={code.opcode} error={code.error_code} "
            f"param={code.param_id} value={code.value!r}"
        )
    elif isinstance(code, dc.InfoReport):
        print(f"ID {motor.node_id}: info {code!r}")
    elif isinstance(code, dc.BootDiagReport):
        print(f"ID {motor.node_id}: boot diag {code!r}")
    else:
        print("msg not received.........")


bus, keep_alive, send_threading, recv_threading = init_and_start("can0", 1, 1)

try:
    motor = make_motor(send_threading, recv_threading, 1)

    print_motor(motor, motor.get_info(timeout=0.5))
    print_motor(motor, motor.get_boot_diag(timeout=0.5))
    print_motor(motor, motor.get_status(timeout=0.5))

    # 位置模式 -> 目标位置。SET_POSITION 是 5 字节，不能补 0 到 8 字节。
    motor.send_mode_cmd(dc.Mode.POSITION)
    time.sleep(0.2)

    for target in (0.8, -0.8, 0.0):
        print(f"-> {target:+.3f} rad")
        motor.send_position_cmd(target)
        time.sleep(1.0)
        print_motor(motor, motor.get_status(timeout=0.5))

finally:
    keep_alive.stop()
    send_threading.my_stop()
    recv_threading.my_stop()
    bus.shutdown()
