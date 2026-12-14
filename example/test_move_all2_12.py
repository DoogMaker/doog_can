"""双臂（12 台）慢速插值示例：每步间隔 30 ms，适合第一次上机调试。

与 ``test_move_all1_12.py`` 相同，但插值更慢、每步都停顿，便于观察是否
有电机报故障；同时演示故障帧与慢状态帧的读取。

运行：``uv run example/test_move_all2_12.py``
"""
import time

import doog_can as dc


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


def print_status(motor: dc.Motor, code) -> None:
    """打印状态 / 慢状态 / 故障 / 参数回读帧。"""
    if isinstance(code, dc.StatusReport):
        print(
            f"ID {motor.node_id:2d}: safety={code.safety!r:12} mode={code.mode!r:10}"
            f" pos={code.position:+.3f} vel={code.velocity:+.3f} tau={code.torque:+.3f}"
        )
    elif isinstance(code, dc.SlowStatusReport):
        print(
            f"ID {motor.node_id:2d}: vbus={code.bus_voltage:5.2f} V"
            f" temp={code.temperature:5.1f} C fault={code.fault_code!r}"
            f" mask={code.fault_mask!r} derating={code.derating}"
            f" action={code.safety_action!r}"
        )
    elif isinstance(code, dc.FaultReport):
        print(
            f"ID {motor.node_id:2d}: FAULT {code.fault_code!r} mask={code.mask!r}"
            f" STATUS1={code.STATUS1!r} STATUS2={code.STATUS2!r}"
        )
    elif isinstance(code, dc.ParameterResponse):
        print(
            f"ID {motor.node_id:2d}: param {code.param_id!r} ->"
            f" {code.error_code!r} {code.value!r}"
        )
    else:
        print(f"ID {motor.node_id:2d}: msg not received.........")


bus1, ka1, tx1, rx1 = init_and_start("can0", 1, 6)
bus2, ka2, tx2, rx2 = init_and_start("can1", 7, 12)

motors: list[dc.Motor] = [make_motor(tx1, rx1, node_id) for node_id in range(1, 7)]
motors += [make_motor(tx2, rx2, node_id) for node_id in range(7, 13)]

q_stand: list[float] = [
    0.0, 1.0, 1.0,
    0.0, -1.0, -1.0,
    0.0, 1.0, 1.0,
    0.0, -1.0, -1.0,
]
q_lie: list[float] = [0.0] * 12

try:
    for motor in motors:
        print_status(motor, motor.get_status(timeout=0.2))

    print("Switching to POSITION ..")
    for motor in motors:
        motor.send_mode_cmd(dc.Mode.POSITION)
    time.sleep(0.5)

    def ramp(start: list[float], end: list[float], steps: int = 50) -> None:
        """慢速线性插值，每步 30 ms。"""
        for step in range(steps):
            ratio = (step + 1) / steps
            for index, motor in enumerate(motors):
                motor.send_position_cmd(
                    start[index] + (end[index] - start[index]) * ratio
                )
            time.sleep(0.03)

    print("Standing ...")
    ramp(q_lie, q_stand)
    time.sleep(2.5)
    for motor in motors:
        print_status(motor, motor.get_status(timeout=0.2))

    print("Lying ...")
    ramp(q_stand, q_lie)
    time.sleep(2.0)

    print("Draining fault frames ..")
    for motor in motors:
        while (fault := motor.recv_fault(timeout=0.0)) is not None:
            print_status(motor, fault)
        if (slow := motor.recv_slow_status(timeout=0.0)) is not None:
            print_status(motor, slow)

finally:
    for keep_alive in (ka1, ka2):
        keep_alive.stop()
    for send_threading in (tx1, tx2):
        send_threading.my_stop()
    for recv_threading in (rx1, rx2):
        recv_threading.my_stop()
    for bus in (bus1, bus2):
        bus.shutdown()
