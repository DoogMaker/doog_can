"""把一台电机的节点号改成另一个值，并确认新节点号能正常回包。

``SET_NODE_ID`` 是 ``0x05``（DLC 2），参数表里的 ``node_id`` 只能读不能写。
改号后心跳必须覆盖新 ID，否则固件会在 COMM_TIMEOUT 后进入故障。

运行：``uv run example/rename_id.py``
"""
import time

import doog_can as dc

OLD_ID = 1
NEW_ID = 5
CAN_NAME = "can0"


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


# 心跳范围要同时覆盖旧 ID 和新 ID，否则改号瞬间新节点就丢心跳。
bus, keep_alive, send_threading, recv_threading = init_and_start(
    CAN_NAME, min(OLD_ID, NEW_ID), max(OLD_ID, NEW_ID)
)

try:
    old_motor = make_motor(send_threading, recv_threading, OLD_ID)
    new_motor = make_motor(send_threading, recv_threading, NEW_ID)

    print(f"改号前 ID {OLD_ID}: {old_motor.get_info(timeout=0.5)!r}")

    old_motor.send_set_node_id_cmd(NEW_ID)
    time.sleep(0.3)

    print(f"改号后 ID {NEW_ID}: {new_motor.get_info(timeout=0.5)!r}")
    status = new_motor.get_status(timeout=0.5)
    print(f"新节点状态: {status!r}")

    if status is None:
        print("新节点没有回包：确认心跳范围包含新 ID，并检查 0x05 是否被拒绝。")

finally:
    keep_alive.stop()
    send_threading.my_stop()
    recv_threading.my_stop()
    bus.shutdown()
