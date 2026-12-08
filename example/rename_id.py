import doog_can as dc
import time

id = 1

def init_and_start():
    bus1 = dc.can_init("can0")
    send_threading = dc.Transmit_Threading(bus1)
    recv_threading = dc.Receive_Threading(bus1)
    ka1 = dc.KeepAlive(1, id, send_threading)
    send_threading.my_start()
    recv_threading.my_start()
    ka1.start()
    return bus1, ka1, send_threading, recv_threading

def print_motor(motor: dc.Motor, code: dc.StatusReport | dc.FaultReport | dc.ParameterResponse | None) -> None:

    if isinstance(code, dc.StatusReport):
        print(f"ID: {motor.node_id} rads: {code.now_rad} current: {code.current} mode: {code.mode.name} speed: {code.speed} status: {code.status.name}")
    elif isinstance(code, dc.FaultReport):
        print(f"ID: {motor.node_id}\ncode: {code.fault_code.name if hasattr(code.fault_code, 'name') else code.fault_code}\nin_back_off: {code.in_backoff}\nvalid: {code.valid_status}\nmask: {code.mask.name}\nSTATUS1: {code.STATUS1.name}\nSTATUS2: {code.STATUS2.name}")
    elif isinstance(code, dc.ParameterResponse):
        print(f"ID: {motor.node_id}\nopcode: {code.opcode}\nerror: {code.error_code}\nparam: {code.param_id}\nvalue: {code.value}")
    else:
        print("msg not received.........")

bus1, ka1, send_threading, recv_threading = init_and_start()

motor_old = dc.Motor(send_threading.messages, recv_threading.msg_dict, recv_threading.fault_msg_dict, 1, recv_threading.param_resp_dict)
motor_new = dc.Motor(send_threading.messages, recv_threading.msg_dict, recv_threading.fault_msg_dict, id, recv_threading.param_resp_dict)

motor_old.send_set_node_number_cmd(id)
motor_new.build_ask_status_cmd()

print_motor(motor_new, motor_new.recv_status(timeout=1.0))


