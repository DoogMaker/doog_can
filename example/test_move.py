import doog_can as dc
import time


class MortorError(Exception):
    pass


def init_and_start():
    bus1 = dc.can_init("can1")
    send_threading = dc.Transmit_Threading(bus1)
    recv_threading = dc.Receive_Threading(bus1)
    ka1 = dc.KeepAlive(1, 2, send_threading)
    send_threading.my_start()
    recv_threading.my_start()
    ka1.start()
    return bus1, ka1, send_threading, recv_threading


def print_motor(motor: dc.Motor, code: dc.StatusReport | dc.FaultReport | dc.ParameterResponse | None) -> None:

    if isinstance(code, dc.StatusReport):
        print(f"ID: {motor.node_id} bus: {code.bus_voltage} current: {code.current} mode: {code.mode.name} speed: {code.speed} status: {code.status.name}")
    elif isinstance(code, dc.FaultReport):
        print(f"ID: {motor.node_id}\ncode: {code.fault_code.name if hasattr(code.fault_code, 'name') else code.fault_code}\nin_back_off: {code.in_backoff}\nvalid: {code.valid_status}\nmask: {code.mask.name}\nSTATUS1: {code.STATUS1.name}\nSTATUS2: {code.STATUS2.name}")
    elif isinstance(code, dc.ParameterResponse):
        print(f"ID: {motor.node_id}\nopcode: {code.opcode}\nerror: {code.error_code}\nparam: {code.param_id}\nvalue: {code.value}")
    else:
        print("msg not received.........")


try:
    bus1, ka1, send_threading, recv_threading = init_and_start()

    motor1 = dc.Motor(send_threading.messages, recv_threading.msg_dict, recv_threading.fault_msg_dict, 1, recv_threading.param_resp_dict)
    motor2 = dc.Motor(send_threading.messages, recv_threading.msg_dict, recv_threading.fault_msg_dict, 2, recv_threading.param_resp_dict)

    # align, then switch to open-loop
    motor1.send_switch_mode_cmd(dc.SwitchMode.ALIGN)
    motor2.send_switch_mode_cmd(dc.SwitchMode.ALIGN)

    motor1.send_switch_mode_cmd(dc.SwitchMode.OPENLOOP)
    motor2.send_switch_mode_cmd(dc.SwitchMode.OPENLOOP)

    motor1.send_ask_status_cmd()
    motor2.send_ask_status_cmd()
    print_motor(motor1, motor1.recv_status(timeout=1.0))
    print_motor(motor2, motor2.recv_status(timeout=1.0))

    # open-loop speed drive
    motor1.send_speed_cmd(6.0)
    motor2.send_speed_cmd(6.0)
    time.sleep(1)

    motor1.send_speed_cmd(-6.0)
    motor2.send_speed_cmd(-6.0)
    time.sleep(1)

    # open-loop voltage drive
    motor1.send_openloop_voltage_cmd(1.0)
    motor2.send_openloop_voltage_cmd(1.0)
    time.sleep(1)

    motor1.send_openloop_voltage_cmd(0.0)
    motor2.send_openloop_voltage_cmd(0.0)

    motor1.send_ask_status_cmd()
    motor2.send_ask_status_cmd()
    print_motor(motor1, motor1.recv_status(timeout=1.0))
    print_motor(motor2, motor2.recv_status(timeout=1.0))

    # Parameter access (0x0A): read -> write -> submit -> save.
    # Requires the motor to be idle; keep it commented out while moving.
    # resp = motor1.read_param(dc.ParamId.SPEED_LOOP_KP, timeout=1.0)
    # print_motor(motor1, resp)
    # motor1.write_param(dc.ParamId.SPEED_LOOP_KP, 0.1)
    # motor1.submit()
    # motor1.save()


finally:
    ka1.stop()
    time.sleep(1)
    print_motor(motor1, motor1.check_motors())
    print_motor(motor2, motor2.check_motors())
    time.sleep(1)
    send_threading.my_stop()
    recv_threading.my_stop()
    bus1.shutdown()
