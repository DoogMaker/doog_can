"""单电机全流程冒烟测试:只读自检 + 温和运动。

新固件烧完、``make can_up CAN=can0`` 之后跑这一个文件,从头到尾把协议走一遍,
每一步都会打印 PASS / FAIL,最后以退出码表达结果:

    uv run example/test_move1_1.py

流程(对应 ``CAN帧全解.md``):

1. ``GET_INFO``(``09``)        -> 信息响应 ``0x480 + node``
2. ``GET_BOOT_DIAG``(``0A``)  -> 启动诊断 ``0x500 + node``
3. ``GET_STATUS``(``07``)     -> 快状态 ``0x200 + node`` / 慢状态 ``0x280 + node``
4. 参数事务 ``GET_ACTIVE / GET_STAGE / WRITE / COMMIT / SAVE``(``08``)
   -> 参数响应 ``0x400 + node``。改完会写回原值再 save,flash 内容净变化为 0。
5. 模式链 ``IDLE -> SPEED -> POSITION -> MIT -> IDLE``
   -> 每段都用快状态确认模式、位置、速度真的跟上了

故意不做的事(都会改变电机状态,不适合日常冒烟):

* ``SET_ESTOP`` / ``CLEAR_FAULT``:会把节点打到 DAMPING/FAULT,需要人工确认台架安全
* ``SET_NODE_ID``:中途失败会留下一个“找不到”的节点,心跳范围也要跟着改
* ``ENTER_BOOTLOADER``:成功不应答且直接把节点踢进 Bootloader,得重新烧固件才能回来

注意:目标值按 20~50 ms 周期重发,而不是发一次等一秒——固件有 ``TARGET_TIMEOUT``,
单发一次目标再干等可能超时进故障。
"""
import time

import doog_can as dc

CAN_NAME = "can0"
NODE_ID = 1

# 运动测试的幅度和时长,觉得太激进就改小。
SPEED_TEST = 2.0            # rad/s(输出侧),固件上限 ±16
POSITION_TEST = 0.3         # rad(输出侧),软限位默认 ±3.14159
MIT_KP_OUT = 3.0            # Nm/rad(输出侧),换算后在电机轴约 0.0192
MIT_KD_OUT = 0.3            # Nm·s/rad(输出侧),换算后在电机轴约 0.0019

# 重发周期:固件有目标超时,目标值不能只发一次。
TARGET_PERIOD = 0.02
MIT_PERIOD = 0.01

failures: list[str] = []


# ---------------------------------------------------------------------------
# 基础设施
# ---------------------------------------------------------------------------
def check(name: str, condition: bool, detail: str = "") -> bool:
    """记录一条检查结果,打印并把失败收集起来。"""
    print(f"[{'PASS' if condition else 'FAIL'}] {name}{'  ' + detail if detail else ''}")
    if not condition:
        failures.append(name)
    return condition


def note(text: str) -> None:
    """打印一条不作为判定的信息。"""
    print(f"[INFO] {text}")


def init_and_start(can_name: str, start_number: int, stop_number: int):
    """打开总线,启动收发线程和保活心跳。"""
    bus = dc.can_init(can_name)
    send_threading = dc.Transmit_Threading(bus)
    recv_threading = dc.Receive_Threading(bus)
    keep_alive = dc.KeepAlive(start_number, stop_number, send_threading)
    send_threading.my_start()
    recv_threading.my_start()
    keep_alive.start()
    return bus, keep_alive, send_threading, recv_threading


def make_motor(send_threading: dc.Transmit_Threading, recv_threading: dc.Receive_Threading, node_id: int) -> dc.Motor:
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


def describe(code) -> str:
    """把任意一类回读帧压成一行文本。"""
    if code is None:
        return "无回包"
    if isinstance(code, dc.StatusReport):
        return (
            f"safety={code.safety!r} mode={code.mode!r} pos={code.position:+.3f} "
            f"vel={code.velocity:+.3f} tau={code.torque:+.3f}"
        )
    if isinstance(code, dc.SlowStatusReport):
        return (
            f"vbus={code.bus_voltage:.2f} V temp={code.temperature:.1f} C "
            f"fault={code.fault_code!r} mask={code.fault_mask!r} "
            f"recover_ready={code.recover_ready} action={code.safety_action!r}"
        )
    if isinstance(code, dc.FaultReport):
        return (
            f"fault={code.fault_code!r} mask={code.mask!r} "
            f"STATUS1={code.STATUS1!r} STATUS2={code.STATUS2!r}"
        )
    if isinstance(code, dc.ParameterResponse):
        return f"opcode={code.opcode!r} error={code.error_code!r} value={code.value!r}"
    if isinstance(code, dc.InfoReport):
        return (
            f"fw={code.firmware_major} hw={code.hardware_version} "
            f"cap={code.capabilities:#04x} proto={code.protocol_version}"
        )
    if isinstance(code, dc.BootDiagReport):
        return (
            f"code={code.code!r} locked={code.permanently_locked} "
            f"motor_ready={code.motor_ready} detail={code.detail:#010x}"
        )
    return repr(code)


def drain_param_responses(motor: dc.Motor) -> None:
    """丢掉队列里残留的参数回包,避免和下一次事务的回包混淆。"""
    while motor.recv_parameter_response(timeout=0.0) is not None:
        pass


def stream(motor: dc.Motor, send, duration: float, period: float) -> dc.StatusReport | None:
    """按固定周期重发目标值,返回这段时间里最新的一帧快状态。

    Args:
        send: 每次调用发一帧目标(位置 / 速度 / MIT)。
        duration: 持续秒数。
        period: 重发周期,必须小于固件目标超时。
    """
    deadline = time.monotonic() + duration
    latest: dc.StatusReport | None = None
    while time.monotonic() < deadline:
        send()
        time.sleep(period)
        report = motor.recv_status(timeout=0.0)
        if report is not None:
            latest = report
    return latest


def wait_mode(motor: dc.Motor, mode: dc.Mode, timeout: float = 0.5) -> dc.StatusReport | None:
    """等待快状态里的模式变成 ``mode``(命令是异步生效的)。"""
    deadline = time.monotonic() + timeout
    latest: dc.StatusReport | None = None
    while time.monotonic() < deadline:
        report = motor.recv_status(timeout=0.05)
        if report is not None:
            latest = report
            if report.mode is mode:
                return report
    return latest


# ---------------------------------------------------------------------------
# 1. 只读自检
# ---------------------------------------------------------------------------
def check_identity(motor: dc.Motor) -> dc.InfoReport | None:
    """GET_INFO:版本、能力位、协议版本。"""
    print("\n== 1. 信息响应 (0x480) ==")
    info = motor.get_info(timeout=0.5)
    check("GET_INFO 有回包", info is not None, describe(info))
    if info is None:
        return None
    check("协议版本 = 1", info.protocol_version == 1, f"proto={info.protocol_version}")
    check("固件主版本 >= 1", info.firmware_major >= 1, f"fw={info.firmware_major}")
    check("信息帧里的节点号 = 本机", info.node_id == motor.node_id, f"node={info.node_id}")
    return info


def check_boot_diag(motor: dc.Motor) -> dc.BootDiagReport | None:
    """GET_BOOT_DIAG:本次上电的自检历史。"""
    print("\n== 2. 启动诊断 (0x500) ==")
    diag = motor.get_boot_diag(timeout=0.5)
    check("GET_BOOT_DIAG 有回包", diag is not None, describe(diag))
    if diag is None:
        return None
    check("上电自检通过 (OK)", diag.code == dc.BootDiagCode.OK, describe(diag))
    check("motor_ready", diag.motor_ready is True, describe(diag))
    if diag.code != dc.BootDiagCode.OK:
        note("诊断是本次上电历史,故障恢复后不清除；detail 含义见 CAN帧全解.md §9")
    return diag


def check_status(motor: dc.Motor) -> dc.StatusReport | None:
    """GET_STATUS:快状态 + 慢状态 + 故障帧回收。"""
    print("\n== 3. 状态反馈 (0x200 / 0x280 / 0x300) ==")
    motor.send_get_status_cmd()
    status = motor.recv_status(timeout=0.5)
    check("快状态有回包", status is not None, describe(status))

    slow = motor.recv_slow_status(timeout=0.1)
    if slow is None:
        note("没有慢状态帧:无故障时固件不附带 0x280,正常")
    else:
        note(f"慢状态: {describe(slow)}")

    while (fault := motor.recv_fault(timeout=0.0)) is not None:
        note(f"故障事件: {describe(fault)}")
    return status


# ---------------------------------------------------------------------------
# 2. 参数事务
# ---------------------------------------------------------------------------
def check_parameters(motor: dc.Motor) -> None:
    """完整走一遍读活动值 / 写暂存 / 读暂存 / 提交 / 写回 / 保存。"""
    print("\n== 4. 参数事务 (0x400) ==")
    param = dc.ParamId.KP_POS

    drain_param_responses(motor)
    active = motor.read_param(param, timeout=0.5)
    if not check(
        "读活动值 KP_POS",
        active is not None and active.error_code == dc.ParamErrorCode.OK,
        describe(active),
    ):
        return
    original = float(active.value)

    # 换一个和当前值不同的目标,才能区分“写成功”和“根本没变”。
    target = 25.0 if abs(original - 25.0) > 1e-6 else 30.0

    motor.write_param(param, target)
    staged = motor.read_param(param, staged=True, timeout=0.5)
    check(
        "写暂存值后读暂存 = 目标值",
        staged is not None and abs(float(staged.value) - target) < 1e-4,
        describe(staged),
    )

    drain_param_responses(motor)
    motor.commit()
    commit = motor.recv_parameter_response(timeout=0.5)
    check(
        "COMMIT 成功",
        commit is not None
        and commit.opcode == dc.ParamRespOpcode.COMMIT
        and commit.error_code == dc.ParamErrorCode.OK,
        describe(commit),
    )

    applied = motor.read_param(param, timeout=0.5)
    check(
        "提交后活动值 = 目标值",
        applied is not None and abs(float(applied.value) - target) < 1e-4,
        describe(applied),
    )

    # 恢复原值:validate=False 是因为原值来自固件,不该被本地表卡住。
    drain_param_responses(motor)
    motor.write_param(param, original, validate=False)
    motor.commit()
    restored = motor.read_param(param, timeout=0.5)
    check(
        "写回原值并提交",
        restored is not None and abs(float(restored.value) - original) < 1e-4,
        describe(restored),
    )

    drain_param_responses(motor)
    motor.save()
    saved = motor.recv_parameter_response(timeout=1.0)
    check(
        "SAVE",
        saved is not None
        and saved.opcode == dc.ParamRespOpcode.SAVE
        and saved.error_code == dc.ParamErrorCode.OK,
        describe(saved),
    )


# ---------------------------------------------------------------------------
# 3. 模式链与温和运动
# ---------------------------------------------------------------------------
def check_modes(motor: dc.Motor) -> None:
    """IDLE -> SPEED -> POSITION -> MIT -> IDLE,每段都回读确认。"""
    print("\n== 5. 模式切换 ==")
    for mode in (dc.Mode.IDLE, dc.Mode.SPEED, dc.Mode.POSITION, dc.Mode.MIT):
        motor.send_mode_cmd(mode)
        status = wait_mode(motor, mode, timeout=0.5)
        check(f"切到 {mode.name}", status is not None and status.mode is mode, describe(status))
    motor.send_mode_cmd(dc.Mode.IDLE)
    wait_mode(motor, dc.Mode.IDLE, timeout=0.5)


def check_speed(motor: dc.Motor) -> None:
    """速度模式:正转、反转、停车,确认速度符号跟得上。"""
    print("\n== 6. 速度模式 ==")
    motor.send_mode_cmd(dc.Mode.SPEED)
    wait_mode(motor, dc.Mode.SPEED, timeout=0.5)

    cases = [
        (SPEED_TEST, "正转", lambda v: v > 0.3 * SPEED_TEST),
        (-SPEED_TEST, "反转", lambda v: v < -0.3 * SPEED_TEST),
        (0.0, "停车", lambda v: abs(v) < 0.3 * SPEED_TEST),
    ]
    for target, name, predicate in cases:
        status = stream(
            motor, lambda t=target: motor.send_speed_cmd(t), duration=0.8, period=TARGET_PERIOD
        )
        check(
            f"速度 {target:+.1f} rad/s({name})",
            status is not None and predicate(status.velocity),
            describe(status),
        )

    motor.send_speed_cmd(0.0)
    motor.send_mode_cmd(dc.Mode.IDLE)
    wait_mode(motor, dc.Mode.IDLE, timeout=0.5)


def check_position(motor: dc.Motor) -> None:
    """位置模式:往 ±0.3 rad 各走一次再回零,容差 0.1 rad。"""
    print("\n== 7. 位置模式 ==")
    motor.send_mode_cmd(dc.Mode.POSITION)
    wait_mode(motor, dc.Mode.POSITION, timeout=0.5)

    for target in (POSITION_TEST, -POSITION_TEST, 0.0):
        status = stream(
            motor, lambda t=target: motor.send_position_cmd(t), duration=1.0, period=TARGET_PERIOD
        )
        check(
            f"位置 {target:+.2f} rad",
            status is not None and abs(status.position - target) < 0.1,
            describe(status),
        )

    motor.send_mode_cmd(dc.Mode.IDLE)
    wait_mode(motor, dc.Mode.IDLE, timeout=0.5)


def check_mit(motor: dc.Motor) -> None:
    """MIT 模式:在当前输出侧位置用很小的增益保位,然后松手。

    MIT 是流式的,必须持续发帧；字段是电机轴坐标,所以先用
    ``output_to_motor_axis`` 把输出侧位置和增益换过去。
    """
    print("\n== 8. MIT 模式 ==")
    status = motor.get_status(timeout=0.5)
    if status is None:
        check("MIT 前读位置", False)
        return
    hold_position = status.position

    motor.send_mode_cmd(dc.Mode.MIT)
    wait_mode(motor, dc.Mode.MIT, timeout=0.5)

    command = dc.output_to_motor_axis(
        q=hold_position,
        v=0.0,
        kp=MIT_KP_OUT,
        kd=MIT_KD_OUT,
        tau=0.0,
    )
    print(
        f"[INFO] 输出侧 q={hold_position:+.3f} rad kp={MIT_KP_OUT:.3f} kd={MIT_KD_OUT:.3f}"
        f" -> 电机轴 q={command.q:+.3f} rad kp={command.kp:.4f} kd={command.kd:.4f}"
    )

    status = stream(
        motor,
        lambda: motor.send_mit_cmd(command.q, command.v, command.kp, command.kd, command.tau),
        duration=1.2,
        period=MIT_PERIOD,
    )
    check(
        "MIT 保位偏差 < 0.1 rad",
        status is not None and abs(status.position - hold_position) < 0.1,
        describe(status),
    )

    # 松手:零增益零力矩,再回 IDLE。
    stream(
        motor,
        lambda: motor.send_mit_cmd(command.q, 0.0, 0.0, 0.0, 0.0),
        duration=0.2,
        period=MIT_PERIOD,
    )
    motor.send_mode_cmd(dc.Mode.IDLE)
    wait_mode(motor, dc.Mode.IDLE, timeout=0.5)


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------
def main() -> int:
    """跑完整流程,返回退出码。"""
    bus, keep_alive, send_threading, recv_threading = init_and_start(CAN_NAME, NODE_ID, NODE_ID)
    try:
        time.sleep(0.2)  # 等心跳把第一帧状态打进来
        motor = make_motor(send_threading, recv_threading, NODE_ID)
        print(f"== 节点 {NODE_ID} on {CAN_NAME} ==")

        info = check_identity(motor)
        diag = check_boot_diag(motor)
        status = check_status(motor)

        # 参数事务要求 IDLE,先回 IDLE 再动参数。
        motor.send_mode_cmd(dc.Mode.IDLE)
        wait_mode(motor, dc.Mode.IDLE, timeout=0.5)
        check_parameters(motor)

        ready = (
            status is not None
            and status.safety is dc.SafetyState.READY
            and (diag is None or diag.motor_ready)
        )
        if not check("节点处于 READY 且自检通过,可以运动", ready, describe(status)):
            note("跳过运动测试:本脚本不会自动发 CLEAR_FAULT,请先人工排查故障")
        else:
            check_modes(motor)
            check_speed(motor)
            check_position(motor)
            check_mit(motor)

        print("\n== 9. 收尾 ==")
        motor.send_mode_cmd(dc.Mode.IDLE)
        final = motor.get_status(timeout=0.5)
        check("收尾回到 IDLE", final is not None and final.mode is dc.Mode.IDLE, describe(final))
        while (fault := motor.recv_fault(timeout=0.0)) is not None:
            note(f"收尾时收到故障事件: {describe(fault)}")
        if (slow := motor.recv_slow_status(timeout=0.0)) is not None:
            note(f"收尾时收到慢状态: {describe(slow)}")

    finally:
        # keep_alive.stop()
        # send_threading.my_stop()
        # recv_threading.my_stop()
        # bus.shutdown()
        pass

    print("\n== 结果 ==")
    if failures:
        print(f"{len(failures)} 项失败:")
        for name in failures:
            print(f"  - {name}")
        return 1
    print("全部通过")

    print("延迟 100...")
    time.sleep(100)
    print("关闭按钮")
    time.sleep(100)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
