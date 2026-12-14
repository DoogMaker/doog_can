import time
import doog_can as dc

def init_and_start(start_number: int, stop_number: int,):
    bus1 = dc.can_init("can0")
    send_threading = dc.Transmit_Threading(bus1)
    recv_threading = dc.Receive_Threading(bus1)
    ka1 = dc.KeepAlive(start_number, stop_number, send_threading)
    send_threading.my_start()
    recv_threading.my_start()
    ka1.start()
    return bus1, ka1, send_threading, recv_threading

def print_motor(motor: dc.Motor, code: dc.StatusReport | dc.FaultReport | dc.ParameterResponse | None) -> None:

    if isinstance(code, dc.StatusReport):
        print(f"ID: {motor.node_id} rad: {code.now_rad} current: {code.current} mode: {code.mode.name} speed: {code.speed} status: {code.status.name}")
    elif isinstance(code, dc.FaultReport):
        print(f"ID: {motor.node_id}\ncode: {code.fault_code.name if hasattr(code.fault_code, 'name') else code.fault_code}\nin_back_off: {code.in_backoff}\nvalid: {code.valid_status}\nmask: {code.mask.name}\nSTATUS1: {code.STATUS1.name}\nSTATUS2: {code.STATUS2.name}")
    elif isinstance(code, dc.ParameterResponse):
        print(f"ID: {motor.node_id}\nopcode: {code.opcode}\nerror: {code.error_code}\nparam: {code.param_id}\nvalue: {code.value}")
    else:
        print("msg not received.........")

bus1, ka1, send_threading1, recv_threading1 = init_and_start(1, 1)

try:
    motor=dc.Motor(send_threading1.messages, recv_threading1.msg_dict, recv_threading1.fault_msg_dict, 1, recv_threading1.param_resp_dict)

    motor.send_switch_mode_cmd(dc.SwitchMode.CLOSED_POSITION)

    motor.send_target_state_cmd(0.8)
    time.sleep(2)
    print("-0.8")
    motor.send_target_state_cmd(-0.8)
    time.sleep(2)
    print("--0.8")
    motor.build_target_state_cmd(0.0)
    time.sleep(2)
    print("-0.0")
    
    rad_current = motor.get_rad_current()
    if rad_current is not None:
        print(f"rad: {rad_current[0]}, current: {rad_current[1]}")

    ka1.stop()
    time.sleep(5)

finally:
    ka1.stop()
    send_threading1.my_stop()
    recv_threading1.my_stop()
    bus1.shutdown()
