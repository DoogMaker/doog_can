import time

import doog_can as dc


class MortorError(Exception):
    pass

CONST_TIMEOUT = 0.5

def init_and_start(start_number: int, stop_number: int,):
    bus1 = dc.can_init("can1")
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

    

bus1, ka1, send_threading, recv_threading = init_and_start(1,6)
motors: list[dc.Motor] = []
for i in range(1, 7):
    motors.append(dc.Motor(send_threading.messages, recv_threading.msg_dict, recv_threading.fault_msg_dict, i+6, recv_threading.param_resp_dict))

try:

    for i in range(0, 6):
        motors[i].send_switch_mode_cmd(dc.SwitchMode.CLOSED_POSITION)
        time.sleep(CONST_TIMEOUT)
        motors[i].send_ask_status_cmd()
        print_motor(motors[i], motors[i].recv_status(timeout=1.0))

    for i in range(0, 6):
        # motors[i].send_target_state_cmd(0.6)
        motors[i].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.POS_LOOP_KP, 50.0)
        time.sleep(0.5)
        motors[i].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
        time.sleep(0.5)
        motors[i].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
        time.sleep(0.5)

        # motors[i].send_target_state_cmd(0.6)
        # time.sleep(CONST_TIMEOUT)
        # print(f"rad: {motors[i].get_rad()}")

        # motors[i].send_target_state_cmd(-0.6)
        # time.sleep(CONST_TIMEOUT)
        # print(f"rad: {motors[i].get_rad()}")
        # motors[i].send_target_state_cmd(0.6)
        # time.sleep(CONST_TIMEOUT)
        # print(f"rad: {motors[i].get_rad()}")

        # motors[i].send_target_state_cmd(-0.6)
        # time.sleep(CONST_TIMEOUT)

    time.sleep(2)

    for i in range(0, 6):
        motors[i].send_ask_status_cmd()
        print_motor(motors[i], motors[i].recv_status(timeout=1.0))

    # Parameter access (0x0A): read -> write -> submit -> save.
    # Requires the motor to be idle; keep it commented out while moving.
    # resp = motor1.read_param(dc.ParamId.SPEED_LOOP_KP, timeout=1.0)
    # print_motor(motor1, resp)
    # motor1.write_param(dc.ParamId.SPEED_LOOP_KP, 0.1)
    # motor1.submit()
    # motor1.save()

    ka1.stop()
    time.sleep(1)
    time.sleep(1)
    send_threading.my_stop()
    recv_threading.my_stop()
    bus1.shutdown()


finally:
    ka1.stop()
    time.sleep(1)
    time.sleep(1)
    send_threading.my_stop()
    recv_threading.my_stop()
    bus1.shutdown()
