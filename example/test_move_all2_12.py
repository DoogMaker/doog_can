import time

import doog_can as dc


class MortorError(Exception):
    pass

def init_and_start(mycan: str, start_number: int, stop_number: int,):
    bus1 = dc.can_init(mycan)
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



bus1, ka1, send_threading1, recv_threading1 = init_and_start("can0",1,6)
bus2, ka2, send_threading2, recv_threading2 = init_and_start("can1",7,12)

motors: list[dc.Motor] = []
for i in range(6):
    motors.append(dc.Motor(send_threading1.messages, recv_threading1.msg_dict, recv_threading1.fault_msg_dict, i+1, recv_threading1.param_resp_dict))
for i in range(6):
    motors.append(dc.Motor(send_threading2.messages, recv_threading2.msg_dict, recv_threading2.fault_msg_dict, i+7, recv_threading2.param_resp_dict))

try:
    # q_stand: list[float] = [
    #     8.02435679e-03, 1.09119811e+00, 8.74849925e-01,
    #     7.19780736e-03, -1.06857587e+00, -8.80129921e-01,
    #     -5.79628210e-03, 1.06915354e+00, 8.83094052e-01,
    #    6.61188469e-03, -1.06887242e+00, -8.81446984e-01
    # ]
    q_stand: list[float] = [
        0.0, 1.0, 1,
        0.0, -1.0, -1,
        0.0, 1.0, 1,
        0.0, -1.0, -1
    ]
    q_lie: list[float] = [
        0,0,0,
        0,0,0,
        0,0,0,
        0,0,0,
    ]

    for motor in motors:
        print_motor(motor, motor.recv_status(timeout=0.1))

    print("Switching model ..")
    for motor in motors:
        motor.send_switch_mode_cmd(dc.SwitchMode.CLOSED_POSITION)

    time.sleep(0.5)

    print("Standing ...")
    for i in range(50):
        for motor_num in range(12):
            motors[motor_num].send_target_state_cmd(
                q_lie[motor_num] + (
                    (q_stand[motor_num]-q_lie[motor_num])*(i+1)/50)
            )
            time.sleep(0.03)

    time.sleep(2.5)
    rads: list[float | None] = []
    for motor in motors:
        rad_current = motor.get_rad_current()
        if rad_current is not None:
            rads.append(rad_current[0])
        time.sleep(0.1)
    print(f"rads is {rads}")
    time.sleep(2.5)

    print("Lie ...")
    for i in range(50):
        for motor_num in range(12):
            motors[motor_num].send_target_state_cmd(
                q_stand[motor_num] + (
                    (q_lie[motor_num]-q_stand[motor_num])*(i+1)/50)
                )
            time.sleep(0.03)


    time.sleep(2)


    ka1.stop()
    send_threading1.my_stop()
    recv_threading1.my_stop()
    bus1.shutdown()
    ka2.stop()
    send_threading2.my_stop()
    recv_threading2.my_stop()
    bus2.shutdown()

finally:
    ka1.stop()
    send_threading1.my_stop()
    recv_threading1.my_stop()
    bus1.shutdown()
    ka2.stop()
    send_threading2.my_stop()
    recv_threading2.my_stop()
    bus2.shutdown()
