"""Behavioural tests for the FlowDrive protocol layer.

``test_doc_examples`` pins the bytes from ``CAN帧全解.md``; this module covers
everything around them: exact DLC handling, value validation, frame routing,
and the small amount of state the ``Motor`` facade keeps.
"""
import queue

import can
import pytest

import doog_can as dc
from doog_can.constants import CMD_DLC, NODE_ID_MAX, NODE_ID_MIN


# ---------------------------------------------------------------------------
# DLC discipline
# ---------------------------------------------------------------------------
def test_command_frames_have_exact_dlc():
    """A command frame must never be padded to 8 bytes."""
    frames = {
        dc.CmdList.SET_MODE: dc.build_set_mode_frame(1, dc.Mode.IDLE),
        dc.CmdList.SET_SPEED: dc.build_set_speed_frame(1, 0.0),
        dc.CmdList.SET_POSITION: dc.build_set_position_frame(1, 0.0),
        dc.CmdList.SET_ESTOP: dc.build_set_estop_frame(1, dc.EstoAction.DAMP),
        dc.CmdList.SET_NODE_ID: dc.build_set_node_id_frame(1, 2),
        dc.CmdList.CLEAR_FAULT: dc.build_clear_fault_frame(1),
        dc.CmdList.GET_STATUS: dc.build_get_status_frame(1),
        dc.CmdList.GET_INFO: dc.build_get_info_frame(1),
        dc.CmdList.GET_BOOT_DIAG: dc.build_get_boot_diag_frame(1),
        dc.CmdList.ENTER_BOOTLOADER: dc.build_enter_bootloader_frame(1),
    }
    for cmd, (_, data) in frames.items():
        assert len(data) == CMD_DLC[cmd], f"{cmd.name} has the wrong DLC"
    assert len(frames[dc.CmdList.SET_POSITION][1]) == 5


def test_param_frame_dlc_depends_on_opcode():
    """Reads, COMMIT and SAVE are 4 bytes; WRITE is 8 bytes."""
    assert len(dc.build_param_frame(1, dc.ParamOpcode.GET_ACTIVE, dc.ParamId.KP_POS)[1]) == 4
    assert len(dc.build_param_frame(1, dc.ParamOpcode.COMMIT)[1]) == 4
    assert len(dc.build_param_frame(1, dc.ParamOpcode.SAVE)[1]) == 4
    assert len(dc.build_param_frame(1, dc.ParamOpcode.WRITE, dc.ParamId.KP_POS, 20.0)[1]) == 8


# ---------------------------------------------------------------------------
# Arbitration IDs
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("node_id", range(NODE_ID_MIN, NODE_ID_MAX + 1))
def test_frame_id_offsets(node_id):
    """Every family is a fixed offset from the node id."""
    assert dc.cmd_frame_id(node_id) == 0x100 + node_id
    assert dc.mit_frame_id(node_id) == 0x110 + node_id
    assert dc.fast_frame_id(node_id) == 0x200 + node_id
    assert dc.slow_frame_id(node_id) == 0x280 + node_id
    assert dc.fault_frame_id(node_id) == 0x300 + node_id
    assert dc.param_frame_id(node_id) == 0x400 + node_id
    assert dc.info_frame_id(node_id) == 0x480 + node_id
    assert dc.boot_diag_frame_id(node_id) == 0x500 + node_id
    assert dc.bootloader_frame_id(node_id) == 0x580 + node_id


@pytest.mark.parametrize("node_id", [0, 13, -1])
def test_node_id_bounds(node_id):
    """Node ids outside 1..12 are rejected on both ends of the command."""
    with pytest.raises(ValueError):
        dc.build_set_mode_frame(node_id, dc.Mode.IDLE)
    with pytest.raises(ValueError):
        dc.build_set_node_id_frame(1, node_id)


@pytest.mark.parametrize(
    ("frame_id", "kind"),
    [
        (0x201, "fast"),
        (0x281, "slow"),
        (0x301, "fault"),
        (0x401, "parameter"),
        (0x481, "info"),
        (0x501, "boot_diag"),
        (0x581, "bootloader"),
        (0x101, None),
        (0x111, None),
        (0x080, None),
        (0x7FF, None),
    ],
)
def test_frame_kind(frame_id, kind):
    """Frame families are recognised by their documented ID bands."""
    assert dc.frame_kind(frame_id) == kind


# ---------------------------------------------------------------------------
# Value validation
# ---------------------------------------------------------------------------
def test_speed_rejects_int16_overflow():
    """13 bits of speed do not fit an int16."""
    with pytest.raises(ValueError, match="speed out of range"):
        dc.build_set_speed_frame(1, 4000.0)


def test_position_rejects_int32_overflow():
    """Positions beyond ~214748 rad do not fit an int32."""
    with pytest.raises(ValueError, match="position out of range"):
        dc.build_set_position_frame(1, 300000.0)


@pytest.mark.parametrize(
    ("kwargs", "field"),
    [
        ({"q": 41.0}, "q"),
        ({"v": 205.0}, "v"),
        ({"kp": 4.1}, "kp"),
        ({"kd": 0.41}, "kd"),
        ({"tau": 2.1}, "tau"),
        ({"kp": -0.001}, "kp"),
    ],
)
def test_mit_rejects_out_of_range(kwargs, field):
    """MIT fields are 12 bits (or 16 for q); the documented ranges are enforced."""
    args = {"q": 0.0, "v": 0.0, "kp": 0.0, "kd": 0.0, "tau": 0.0} | kwargs
    with pytest.raises(ValueError, match=f"{field} out of range"):
        dc.build_mit_frame(1, **args)


def test_mit_rejects_nan():
    """NaN cannot be encoded into an integer field."""
    with pytest.raises(ValueError, match="finite"):
        dc.build_set_speed_frame(1, float("nan"))


def test_mode_and_estop_reject_unknown_values():
    """Enum values are checked before the frame is built."""
    with pytest.raises(ValueError):
        dc.build_set_mode_frame(1, 9)
    with pytest.raises(ValueError):
        dc.build_set_estop_frame(1, 3)


def test_parameter_validation():
    """The documented access and range rules are available on the host."""
    dc.check_param_value(dc.ParamId.KP_POS, 20.0)
    dc.check_param_value(dc.ParamId.POS_ERR_TIMEOUT_MS, 2000)

    with pytest.raises(ValueError, match="read-only"):
        dc.check_param_value(dc.ParamId.NODE_ID, 5)
    with pytest.raises(ValueError, match="out of range"):
        dc.check_param_value(dc.ParamId.POS_ERROR_LIMIT, 7.0)
    with pytest.raises(ValueError, match="integer"):
        dc.check_param_value(dc.ParamId.POS_ERR_TIMEOUT_MS, 1.5)
    with pytest.raises(ValueError, match="unknown parameter"):
        dc.check_param_value(0x0999, 1.0)


def test_param_builder_rejects_inconsistent_requests():
    """A transaction only carries the fields its opcode defines."""
    with pytest.raises(ValueError, match="needs a parameter id"):
        dc.build_param_frame(1, dc.ParamOpcode.GET_ACTIVE)
    with pytest.raises(ValueError, match="does not carry a value"):
        dc.build_param_frame(1, dc.ParamOpcode.GET_ACTIVE, dc.ParamId.KP_POS, 1.0)
    with pytest.raises(ValueError, match="WRITE needs"):
        dc.build_param_frame(1, dc.ParamOpcode.WRITE, dc.ParamId.KP_POS)
    with pytest.raises(ValueError, match="must be 0"):
        dc.build_param_frame(1, dc.ParamOpcode.COMMIT, dc.ParamId.KP_POS)


def test_param_builder_validate_flag():
    """Validation is opt-in so documented failure cases stay reproducible."""
    dc.build_param_frame(1, dc.ParamOpcode.WRITE, dc.ParamId.NODE_ID, 5)
    with pytest.raises(ValueError, match="read-only"):
        dc.build_param_frame(1, dc.ParamOpcode.WRITE, dc.ParamId.NODE_ID, 5, validate=True)


# ---------------------------------------------------------------------------
# MIT round trip and axis conversion
# ---------------------------------------------------------------------------
def test_mit_round_trip():
    """Every MIT field survives an encode/decode cycle within half an LSB."""
    values = {"q": 3.75, "v": -42.3, "kp": 1.234, "kd": 0.05, "tau": -0.8}
    _, data = dc.build_mit_frame(1, **values)
    decoded = dc.decode_mit(data)
    assert decoded.q == pytest.approx(values["q"], abs=dc.constants.MIT_Q_LSB / 2)
    assert decoded.v == pytest.approx(values["v"], abs=dc.constants.MIT_V_LSB / 2)
    assert decoded.kp == pytest.approx(values["kp"], abs=dc.constants.MIT_KP_LSB / 2)
    assert decoded.kd == pytest.approx(values["kd"], abs=dc.constants.MIT_KD_LSB / 2)
    assert decoded.tau == pytest.approx(values["tau"], abs=dc.constants.MIT_TAU_LSB / 2)


def test_axis_conversion_round_trip():
    """Output-side MIT values convert to the motor shaft and back."""
    motor = dc.output_to_motor_axis(1.0, 10.0, 0.64, 0.128, 1.2)
    assert motor.q == pytest.approx(12.5)
    assert motor.v == pytest.approx(125.0)
    assert motor.kp == pytest.approx(0.64 / 12.5**2)
    assert motor.kd == pytest.approx(0.128 / 12.5**2)
    assert motor.tau == pytest.approx(1.2 / 12.5)

    output = dc.motor_to_output_axis(motor.q, motor.v, motor.kp, motor.kd, motor.tau)
    assert output.q == pytest.approx(1.0)
    assert output.v == pytest.approx(10.0)
    assert output.kp == pytest.approx(0.64)
    assert output.kd == pytest.approx(0.128)
    assert output.tau == pytest.approx(1.2)


# ---------------------------------------------------------------------------
# Decoder rejection
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    "decoder",
    [
        dc.decode_fast_status,
        dc.decode_slow_status,
        dc.decode_fault,
        dc.decode_parameter_response,
        dc.decode_info,
        dc.decode_boot_diag,
        dc.decode_bootloader_reject,
        dc.decode_mit,
    ],
)
@pytest.mark.parametrize("length", [0, 7, 9])
def test_decoders_require_eight_bytes(decoder, length):
    """Feedback frames are fixed 8 byte records."""
    with pytest.raises(ValueError):
        decoder(bytes(length))


def test_decode_by_frame_id_dispatch():
    """The dispatcher picks the decoder from the frame family."""
    assert isinstance(
        dc.decode_by_frame_id(1, 0x201, bytes.fromhex("0002000000000000")),
        dc.StatusReport,
    )
    assert isinstance(
        dc.decode_by_frame_id(1, 0x281, bytes.fromhex("6009C50100000003")),
        dc.SlowStatusReport,
    )
    assert isinstance(
        dc.decode_by_frame_id(1, 0x301, bytes.fromhex("0103020040000000")),
        dc.FaultReport,
    )
    assert isinstance(
        dc.decode_by_frame_id(1, 0x401, bytes.fromhex("80000101CDCC4C3D")),
        dc.ParameterResponse,
    )
    assert isinstance(
        dc.decode_by_frame_id(1, 0x481, bytes.fromhex("010001010F010000")),
        dc.InfoReport,
    )
    assert isinstance(
        dc.decode_by_frame_id(1, 0x501, bytes.fromhex("0000010000000000")),
        dc.BootDiagReport,
    )
    assert isinstance(
        dc.decode_by_frame_id(1, 0x581, bytes.fromhex("0B01000000000000")),
        dc.BootloaderRejectReport,
    )
    assert dc.decode_by_frame_id(1, 0x123, bytes(8)) is None


# ---------------------------------------------------------------------------
# Receive routing and the Motor facade
# ---------------------------------------------------------------------------
def _message(frame_id: int, data: bytes) -> can.Message:
    """Build a received-can.Message for routing tests."""
    return can.Message(arbitration_id=frame_id, is_extended_id=False, data=data)


def test_receive_thread_routes_every_family():
    """Each feedback family lands in its own per-node queue."""
    receiver = dc.Receive_Threading(bus=None)  # type: ignore[arg-type]
    payload = bytes.fromhex("0002000000000000")

    receiver._filter(_message(0x201, payload))
    receiver._filter(_message(0x281, bytes.fromhex("6009C50100000003")))
    receiver._filter(_message(0x301, bytes.fromhex("0103020040000000")))
    receiver._filter(_message(0x401, bytes.fromhex("80000101CDCC4C3D")))
    receiver._filter(_message(0x481, bytes.fromhex("010001010F010000")))
    receiver._filter(_message(0x501, bytes.fromhex("0000010000000000")))
    receiver._filter(_message(0x581, bytes.fromhex("0B01000000000000")))
    receiver._filter(_message(0x123, payload))  # unrelated, must be ignored

    assert receiver.msg_dict[1].qsize() == 1
    assert receiver.slow_msg_dict[1].qsize() == 1
    assert receiver.fault_msg_dict[1].qsize() == 1
    assert receiver.param_resp_dict[1].qsize() == 1
    assert receiver.info_dict[1].qsize() == 1
    assert receiver.boot_diag_dict[1].qsize() == 1
    assert receiver.bootloader_dict[1].qsize() == 1
    assert receiver.msg_dict[2].qsize() == 0


def test_receive_thread_keeps_the_latest_fast_status():
    """Fast status is periodic: the queue keeps one frame, not a backlog."""
    receiver = dc.Receive_Threading(bus=None)  # type: ignore[arg-type]
    receiver._filter(_message(0x201, bytes(8)))
    receiver._filter(_message(0x201, bytes.fromhex("0002000000000000")))
    assert receiver.msg_dict[1].qsize() == 1
    assert receiver.msg_dict[1].get_nowait().data == bytes.fromhex("0002000000000000")


def _motor() -> dc.Motor:
    """Build a Motor wired to fresh in-memory queues for node 1."""
    return dc.Motor(
        queue.Queue(),
        {1: queue.Queue()},
        {1: queue.Queue()},
        1,
        {1: queue.Queue()},
        slow_msg_dict={1: queue.Queue()},
        info_dict={1: queue.Queue()},
        boot_diag_dict={1: queue.Queue()},
        bootloader_dict={1: queue.Queue()},
    )


def test_motor_queues_exact_frames():
    """Motor builders keep the documented DLC and payload."""
    motor = _motor()
    motor.send_position_cmd(1.5)  # type: ignore[union-attr]
    motor.send_speed_cmd(-5.0)  # type: ignore[union-attr]
    motor.send_get_status_cmd()  # type: ignore[union-attr]

    sent = motor.message
    first = sent.get_nowait()
    second = sent.get_nowait()
    third = sent.get_nowait()
    assert (first.arbitration_id, bytes(first.data)) == (0x101, bytes.fromhex("03983A0000"))
    assert (second.arbitration_id, bytes(second.data)) == (0x101, bytes.fromhex("02CEFF"))
    assert (third.arbitration_id, bytes(third.data)) == (0x101, bytes.fromhex("07"))


def test_motor_receives_and_decodes_status():
    """Motor.recv_status pops the fast status queue and decodes it."""
    motor = _motor()
    motor.recv_dir[1].put(_message(0x201, bytes.fromhex("0002000000000000")))
    report = motor.recv_status()
    assert report is not None
    assert report.mode is dc.Mode.POSITION
    assert report.position == pytest.approx(0.0)


def test_motor_read_param_times_out_without_a_response():
    """read_param returns None instead of blocking forever on a silent node."""
    motor = _motor()
    assert motor.read_param(dc.ParamId.KP_POS, timeout=0.01) is None


# ---------------------------------------------------------------------------
# Keep-alive
# ---------------------------------------------------------------------------
class _RecordingTransmitter:
    """Stand-in for Transmit_Threading that records queued frames."""

    def __init__(self) -> None:
        self.frames: list[can.Message] = []

    def transmit_slot(self, msg: can.Message) -> None:
        self.frames.append(msg)


def test_keepalive_polls_with_get_status():
    """The heartbeat is GET_STATUS (DLC 1), not the ignored 0x080 broadcast."""
    transmitter = _RecordingTransmitter()
    keep_alive = dc.KeepAlive(1, 2, transmitter)  # type: ignore[arg-type]
    keep_alive.start()
    try:
        import time

        time.sleep(0.1)
    finally:
        keep_alive.stop()

    assert transmitter.frames, "keep-alive sent nothing"
    assert {msg.arbitration_id for msg in transmitter.frames} == {0x101, 0x102}
    for msg in transmitter.frames:
        assert bytes(msg.data) == b"\x07"
        assert msg.dlc == 1
