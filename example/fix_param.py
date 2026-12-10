import doog_can as dc
import time

def init_and_start():
    bus1 = dc.can_init("can0")
    send_threading = dc.Transmit_Threading(bus1)
    recv_threading = dc.Receive_Threading(bus1)
    ka1 = dc.KeepAlive(1, 3, send_threading)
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

motors: list[dc.Motor] = []
for i in range(3):
    motor = dc.Motor(send_threading.messages, recv_threading.msg_dict, recv_threading.fault_msg_dict,i+1, recv_threading.param_resp_dict)
    motors.append(motor)

for i in range(3):
    motors[i].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.POS_LOOP_KI, 1.5)
    time.sleep(0.5)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.5)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
    time.sleep(0.5)
print("KI Done")

for i in range(3):
    motors[i].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.POS_LOOP_KD, 0)
    time.sleep(0.5)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.5)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
    time.sleep(0.5)
print("KD Done")

for i in range(3):
    motors[i].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.POS_LOOP_KP, 50)
    time.sleep(0.5)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.5)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
print("KP Done")

for i in range(3):
    motors[i].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.POSITION_ERROR_TIMEOUT_TICK, 600)
    time.sleep(0.5)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.5)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
print("POSITION_ERROR_TIMEOUT_TICK Done")


time.sleep(1.0)
ka1.stop()
send_threading.my_stop()
recv_threading.my_stop()
send_threading.join()
recv_threading.join()
bus1.shutdown()
