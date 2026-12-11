import time

import doog_can as dc


def init_and_start(this_can: str, id_sa: int, id_so: int):
    bus = dc.can_init(this_can)
    send_threading = dc.Transmit_Threading(bus)
    recv_threading = dc.Receive_Threading(bus)
    ka = dc.KeepAlive(id_sa, id_so, send_threading)
    send_threading.my_start()
    recv_threading.my_start()
    ka.start()
    return bus, ka, send_threading, recv_threading

def print_motor(motor: dc.Motor, code: dc.StatusReport | dc.FaultReport | dc.ParameterResponse | None) -> None:

    if isinstance(code, dc.StatusReport):
        print(f"ID: {motor.node_id} rads: {code.now_rad} current: {code.current} mode: {code.mode.name} speed: {code.speed} status: {code.status.name}")
    elif isinstance(code, dc.FaultReport):
        print(f"ID: {motor.node_id}\ncode: {code.fault_code.name if hasattr(code.fault_code, 'name') else code.fault_code}\nin_back_off: {code.in_backoff}\nvalid: {code.valid_status}\nmask: {code.mask.name}\nSTATUS1: {code.STATUS1.name}\nSTATUS2: {code.STATUS2.name}")
    elif isinstance(code, dc.ParameterResponse):
        print(f"ID: {motor.node_id}\nopcode: {code.opcode}\nerror: {code.error_code}\nparam: {code.param_id}\nvalue: {code.value}")
    else:
        print("msg not received.........")

bus1, ka1, send_threading1, recv_threading1 = init_and_start("can0", 1, 6)
bus2, ka2, send_threading2, recv_threading2 = init_and_start("can1", 7, 12)
motors: list[dc.Motor] = []
for i in range(6):
    motor = dc.Motor(send_threading1.messages, recv_threading1.msg_dict, recv_threading1.fault_msg_dict,i+1, recv_threading1.param_resp_dict)
    motors.append(motor)
for i in range(6,12):
    motor = dc.Motor(send_threading2.messages, recv_threading2.msg_dict, recv_threading2.fault_msg_dict,i+1, recv_threading2.param_resp_dict)
    motors.append(motor)

for i in range(12):
    motors[i].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.POS_LOOP_KI, 1.5)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
    time.sleep(0.01)
print("KI Done")

for i in range(12):
    motors[i].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.POS_LOOP_KD, 0)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
    time.sleep(0.01)
print("KD Done")

for i in range(12):
    motors[i].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.POS_LOOP_KP, 100)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
    time.sleep(0.01)
print("KP Done")

for i in range(12):
    motors[i].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.POSITION_ERROR_TIMEOUT_TICK, 2000)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
    time.sleep(0.01)
print("POSITION_ERROR_TIMEOUT_TICK Done")

for i in range(12):
    motors[i].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.SPEED_LOOP_KP, 0.8)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
    time.sleep(0.01)
print("SPEED_LOOP_KP Done")

for i in range(12):
    motors[i].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.SPEED_LOOP_KI, 1.5)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
    time.sleep(0.01)
print("SPEED_LOOP_KI Done")
# 010D 0.005
# 010E 0.01

for i in range(12):
    motors[i].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.FEEDFORWARD_INERTIA, 0.005)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
    time.sleep(0.01)
print("FEEDFORWARD_INERTIA Done")

for i in range(12):
    motors[i].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.FEEDFORWARD_VISCOSITY, 0.01)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.01)
    motors[i].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
    time.sleep(0.01)
print("FEEDFORWARD_VISCOSITY Done")

for i in [3, 6, 9, 12]:
    motors[i-1].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.FEEDFORWARD_INERTIA, 0.01)
    time.sleep(0.01)
    motors[i-1].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.01)
    motors[i-1].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
    time.sleep(0.01)
print("FEEDFORWARD_INERTIA Done")

for i in [3, 6, 9, 12]:
    motors[i-1].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.FEEDFORWARD_VISCOSITY, 0.02)
    time.sleep(0.01)
    motors[i-1].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.01)
    motors[i-1].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
    time.sleep(0.01)
print("FEEDFORWARD_VISCOSITY Done")

for i in [3, 6, 9, 12]:
    motors[i-1].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.POSITION_ERROR_THRESHOLD, 0.1)
    time.sleep(0.01)
    motors[i-1].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.01)
    motors[i-1].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
    time.sleep(0.01)
print("FEEDFORWARD_VISCOSITY Done")

for i in [3, 6, 9, 12]:
    motors[i-1].send_parameter_cmd(dc.ParamOpcode.WRITE_TEMPORARY, dc.ParamId.POSITION_ERROR_TIMEOUT_TICK, 2000)
    time.sleep(0.01)
    motors[i-1].send_parameter_cmd(dc.ParamOpcode.SUBMIT, None, None)
    time.sleep(0.01)
    motors[i-1].send_parameter_cmd(dc.ParamOpcode.SAVE, None, None)
    time.sleep(0.01)
print("FEEDFORWARD_VISCOSITY Done")

# 0117 0.1
# 0115 2000

time.sleep(1.0)
ka1.stop()
ka2.stop()
send_threading1.my_stop()
recv_threading1.my_stop()
send_threading2.my_stop()
recv_threading2.my_stop()
bus1.shutdown()
bus2.shutdown()
