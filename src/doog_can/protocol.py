"""Encode and decode CAN frames for the motor protocol.

This module converts high-level commands and physical values into raw CAN
frames, and parses received feedback frames back into typed reports. The byte
layouts mirror the Rust reference implementation in
``reference_examples/flow_driver`` (``src/protocol/encode.rs`` and
``src/protocol/decode.rs``).
"""
from dataclasses import dataclass
import math
import struct

from .constants import (
    CMD_FRAME_ID_BASE,
    FEEDBACK_FRAME_ID_BASE,
    FEEDBACK_FAULT_ID_BASE,
    FEEDBACK_PARAM_ID_BASE,
    NODE_ID_MIN,
    NODE_ID_MAX,
    CAN_DATA_LEN,
    SCALE_SPEED,
    SCALE_VOLTAGE,
    SCALE_TORQUE,
    SCALE_POSITION,
    SCALE_CURRENT,
    SCALE_BUS_VOLTAGE,
    MotorFaultCode_mask,
    MotorFaultCode_ff,
    MotorFaultCode_ss,
    MotorFaultCode_z,
    SystemStatus,
    FeedbackMode,
    SwitchMode,
    Direction,
    CmdList,
    ParamOpcode,
    ParamRespOpcode,
    ParamErrorCode,
    ParamId,
    FaultGroupBitmap,
)

# Inclusive arbitration ID ranges of the three feedback frame families.
STATUS_FRAME_ID_MIN: int = FEEDBACK_FRAME_ID_BASE + NODE_ID_MIN
STATUS_FRAME_ID_MAX: int = FEEDBACK_FRAME_ID_BASE + NODE_ID_MAX
FAULT_FRAME_ID_MIN: int = FEEDBACK_FAULT_ID_BASE + NODE_ID_MIN
FAULT_FRAME_ID_MAX: int = FEEDBACK_FAULT_ID_BASE + NODE_ID_MAX
PARAM_FRAME_ID_MIN: int = FEEDBACK_PARAM_ID_BASE + NODE_ID_MIN
PARAM_FRAME_ID_MAX: int = FEEDBACK_PARAM_ID_BASE + NODE_ID_MAX


class IDError(Exception):
    """Raised when a received CAN frame has an unexpected ID."""
    pass


@dataclass(frozen=True)
class FaultReport:
    """Decoded motor fault report (``FaultDetailsFrame`` in Rust).

    Attributes:
        fault_code: Primary motor fault category.
        in_backoff: Whether the motor is in backoff (byte1 bit0).
        valid_status: Whether the driver registers are present. The firmware
            reports this as byte1 being exactly ``0x03``.
        mask: Active fault mask bits.
        STATUS1: Driver fault register 1 (only valid for hardware faults).
        STATUS2: Driver fault register 2 (only valid for hardware faults).
    """
    fault_code: MotorFaultCode_z | int
    in_backoff: bool
    valid_status: bool
    mask: MotorFaultCode_mask
    STATUS1: MotorFaultCode_ff
    STATUS2: MotorFaultCode_ss


# Backwards compatible alias.
FaultrCode = FaultReport


@dataclass(frozen=True)
class StatusReport:
    """Decoded motor status feedback.

    Attributes:
        status: Current system status of the motor.
        speed: Measured speed in rad/s.
        current: Measured phase current in A.
        mode: Active feedback (control) mode.
        bus_voltage: Measured bus voltage in V.
    """
    status: SystemStatus
    speed: float
    current: float
    mode: FeedbackMode
    bus_voltage: float


@dataclass(frozen=True)
class ParameterResponse:
    """Decoded parameter response frame (``ParameterResponseFrame`` in Rust).

    Attributes:
        opcode: Echoed request opcode (``request | 0x80``).
        error_code: Result code of the request.
        param_id: Parameter identifier the response refers to.
        value: Interpreted payload; a ``float`` for a successful read, a
            :class:`FaultGroupBitmap` for a failed submit readback, and the raw
            4 bytes for anything else.
        raw: The raw 4 payload bytes, always available so that non-float
            parameters (u32 counters, versions, bitmaps) stay recoverable.
    """
    opcode: ParamRespOpcode | int
    error_code: ParamErrorCode | int
    param_id: ParamId | int
    value: float | FaultGroupBitmap | bytes
    raw: bytes


def _round_half_away(value: float) -> int:
    """Round ``value`` to the nearest integer, halves away from zero.

    Rust's ``f32::round`` rounds half away from zero while Python's built-in
    ``round`` uses banker's rounding, so the two disagree on exact halves.
    """
    if value >= 0:
        return int(math.floor(value + 0.5))
    return int(math.ceil(value - 0.5))


def _check_node_id(node_id: int) -> None:
    """Validate that a node ID is within the supported range.

    Raises:
        ValueError: The node ID is outside [NODE_ID_MIN, NODE_ID_MAX].
    """
    if node_id < NODE_ID_MIN or node_id > NODE_ID_MAX:
        raise ValueError(f"node out of range: {NODE_ID_MIN}-{NODE_ID_MAX}, got {node_id}")


def cmd_frame_id(node_id: int) -> int:
    """Compute the arbitration ID of a command frame for a node.

    Args:
        node_id: ID of the target motor node.

    Returns:
        The arbitration ID used to send commands to the node.

    Raises:
        ValueError: The node ID is outside the supported range.
    """
    _check_node_id(node_id)
    return CMD_FRAME_ID_BASE + node_id


def feedback_frame_id(node_id: int) -> int:
    """Compute the arbitration ID of a status feedback frame for a node.

    Args:
        node_id: ID of the target motor node.

    Returns:
        The arbitration ID on which status feedback is received.

    Raises:
        ValueError: The node ID is outside the supported range.
    """
    _check_node_id(node_id)
    return FEEDBACK_FRAME_ID_BASE + node_id


def feedback_fault_id(node_id: int) -> int:
    """Compute the arbitration ID of a fault detail frame for a node.

    Args:
        node_id: ID of the target motor node.

    Returns:
        The arbitration ID on which fault details are received.

    Raises:
        ValueError: The node ID is outside the supported range.
    """
    _check_node_id(node_id)
    return FEEDBACK_FAULT_ID_BASE + node_id


def feedback_param_id(node_id: int) -> int:
    """Compute the arbitration ID of a parameter response frame for a node.

    Args:
        node_id: ID of the target motor node.

    Returns:
        The arbitration ID on which parameter responses are received.

    Raises:
        ValueError: The node ID is outside the supported range.
    """
    _check_node_id(node_id)
    return FEEDBACK_PARAM_ID_BASE + node_id


def frame_kind(frame_id: int) -> str | None:
    """Classify a received arbitration ID.

    Args:
        frame_id: Arbitration ID of a received frame.

    Returns:
        ``"status"``, ``"fault"``, ``"parameter"``, or ``None`` when the ID does
        not belong to any feedback family.
    """
    if STATUS_FRAME_ID_MIN <= frame_id <= STATUS_FRAME_ID_MAX:
        return "status"
    if FAULT_FRAME_ID_MIN <= frame_id <= FAULT_FRAME_ID_MAX:
        return "fault"
    if PARAM_FRAME_ID_MIN <= frame_id <= PARAM_FRAME_ID_MAX:
        return "parameter"
    return None


def _pack_int16(value: float, scale: int) -> bytes:
    """Scale a float and pack it into a signed 16-bit little-endian value.

    Args:
        value: Physical value to encode.
        scale: Multiplier applied before rounding to an integer.

    Returns:
        Two bytes representing the signed 16-bit integer.

    Raises:
        ValueError: The scaled value does not fit in a signed 16-bit integer.
    """
    rounded: int = _round_half_away(value * scale)
    if not (-32768 <= rounded <= 32767):
        raise ValueError(f"value out of range: {-32768/scale:.2f}-{32767/scale:.2f}, got {value}")
    return rounded.to_bytes(2, "little", signed=True)


def _pack_int32(value: float, scale: int) -> bytes:
    """Scale a float and pack it into a signed 32-bit little-endian value.

    Args:
        value: Physical value to encode.
        scale: Multiplier applied before rounding to an integer.

    Returns:
        Four bytes representing the signed 32-bit integer.

    Raises:
        ValueError: The scaled value does not fit in a signed 32-bit integer.
    """
    rounded: int = _round_half_away(value * scale)
    if not (-2147483648 <= rounded <= 2147483647):
        raise ValueError(f"value out of range: {-2147483648/scale:.2f}-{2147483647/scale:.2f}, got {value}")
    return rounded.to_bytes(4, "little", signed=True)


def _pack_f32(value: float) -> bytes:
    """Pack a float into its raw little-endian IEEE-754 single precision bytes.

    Raises:
        ValueError: The value cannot be represented as a 32-bit float.
    """
    try:
        return struct.pack("<f", value)
    except (OverflowError, struct.error) as exc:
        raise ValueError(f"value out of float32 range: {value}") from exc


def build_frame(node_id: int, cmd: int, value: float = 0) -> tuple[int, bytes]:
    """Build a CAN frame for the given command and value.

    This keeps the historical signature used by the keep-alive loop. Commands
    that carry more than one argument have dedicated builders:
    :func:`build_set_node_number_frame` and :func:`build_parameter_frame`.

    Args:
        node_id: ID of the target motor node.
        cmd: Command identifier from CmdList.
        value: Physical value associated with the command.

    Returns:
        A tuple of the arbitration ID and the padded CAN data bytes.

    Raises:
        ValueError: The command is unknown, needs a dedicated builder, or the
            payload does not fit in the CAN data field.
    """
    frame_id = cmd_frame_id(node_id)
    match cmd:
        case CmdList.TARGET_SPEED:
            payload = _pack_int16(value, SCALE_SPEED)
        case CmdList.OPENLOOP_VOLTAGE:
            payload = _pack_int16(value, SCALE_VOLTAGE)
        case CmdList.SWITCH_MODELS:
            payload = bytes([SwitchMode(value)])
        case CmdList.SET_DIRECTION:
            payload = bytes([Direction(value)])
        case CmdList.TARGET_TORQUE:
            payload = _pack_int16(value, SCALE_TORQUE)
        case CmdList.TARGET_STATE:
            payload = _pack_int32(value, SCALE_POSITION)
        case CmdList.KEEPALIVE:
            payload = b""
        case CmdList.ASKSTATUS:
            payload = b""
        case CmdList.SET_NODE_NUMBER:
            raise ValueError(
                "SET_NODE_NUMBER needs a new node id, use build_set_node_number_frame()"
            )
        case CmdList.GENERAL_PARAMETERS:
            raise ValueError(
                "GENERAL_PARAMETERS needs opcode/param_id/value, use build_parameter_frame()"
            )
        case _:
            raise ValueError(f"This command not alive: {cmd:#x}" if isinstance(cmd, int)
                             else f"This command not alive: {cmd}")

    if len(payload) > CAN_DATA_LEN - 1:
        raise ValueError(f"payload max {CAN_DATA_LEN - 1} bytes, but {len(payload)} bytes")

    data = bytes([int(cmd)]) + payload
    return frame_id, data.ljust(CAN_DATA_LEN, b"\x00")


def build_set_node_number_frame(node_id: int, new_node_id: int) -> tuple[int, bytes]:
    """Build a frame that reassigns the node ID of a motor.

    Args:
        node_id: Current ID of the target motor node.
        new_node_id: Node ID the motor should switch to.

    Returns:
        A tuple of the arbitration ID and the padded CAN data bytes.

    Raises:
        ValueError: Either node ID is outside the supported range.
    """
    _check_node_id(new_node_id)
    frame_id = cmd_frame_id(node_id)
    data = bytes([CmdList.SET_NODE_NUMBER, new_node_id])
    return frame_id, data.ljust(CAN_DATA_LEN, b"\x00")


def build_parameter_frame(
    node_id: int,
    opcode: int,
    param_id: int | None = None,
    value: float | None = None,
) -> tuple[int, bytes]:
    """Build a GENERAL_PARAMETERS frame (read/write/submit/save/reset).

    Args:
        node_id: ID of the target motor node.
        opcode: Operation from :class:`ParamOpcode`.
        param_id: Parameter identifier (``ParamId``) or ``None`` for operations
            that act on the whole staged set (submit/save/reset).
        value: New parameter value, only used by write operations. The value is
            transmitted as a raw little-endian float32, without scaling.

    Returns:
        A tuple of the arbitration ID and the padded CAN data bytes.

    Raises:
        ValueError: The opcode, parameter ID, or value is invalid.
    """
    frame_id = cmd_frame_id(node_id)
    data = bytearray(CAN_DATA_LEN)
    data[0] = CmdList.GENERAL_PARAMETERS
    data[1] = int(ParamOpcode(opcode))

    if param_id is not None:
        param_id = int(param_id)
        if not (0 <= param_id <= 0xFFFF):
            raise ValueError(f"param_id out of range: 0-65535, got {param_id}")
        data[2:4] = param_id.to_bytes(2, "little")

    if value is not None:
        data[4:8] = _pack_f32(value)

    return frame_id, bytes(data)


def decode_frame(msgdata: bytes) -> StatusReport:
    """Decode a status feedback frame into a StatusReport.

    Args:
        msgdata: Raw CAN data bytes of length CAN_DATA_LEN.

    Returns:
        The decoded status report.

    Raises:
        ValueError: The data length is not CAN_DATA_LEN.
    """
    if len(msgdata) != CAN_DATA_LEN:
        raise ValueError(f"msgdata should {CAN_DATA_LEN} bytes, but {len(msgdata)} bytes")
    return StatusReport(
        status=SystemStatus(msgdata[0]),
        speed=int.from_bytes(msgdata[1:3], "little", signed=True) / SCALE_SPEED,
        current=int.from_bytes(msgdata[3:5], "little", signed=True) / SCALE_CURRENT,
        mode=FeedbackMode(msgdata[5]),
        bus_voltage=int.from_bytes(msgdata[6:8], "little", signed=True) / SCALE_BUS_VOLTAGE,
    )


def decode_faultcode(msgdata: bytes) -> FaultReport:
    """Decode a fault detail frame into a FaultReport.

    Args:
        msgdata: Raw CAN data bytes of length CAN_DATA_LEN.

    Returns:
        The decoded fault report.

    Raises:
        ValueError: The data length is not CAN_DATA_LEN.
    """
    if len(msgdata) != CAN_DATA_LEN:
        raise ValueError(f"msgdata should {CAN_DATA_LEN} bytes, but {len(msgdata)} bytes")

    try:
        fault_code: MotorFaultCode_z | int = MotorFaultCode_z(msgdata[0])
    except ValueError:
        fault_code = msgdata[0]

    in_backoff = bool(msgdata[1] & 0x01)
    # The firmware sets byte1 to exactly 0x03 when the driver registers are
    # valid; anything else means STATUS1/STATUS2 carry no information.
    valid_status = msgdata[1] == 0x03

    mask = MotorFaultCode_mask(int.from_bytes(msgdata[2:4], "little"))
    if valid_status:
        status1 = MotorFaultCode_ff(int.from_bytes(msgdata[4:6], "little"))
        status2 = MotorFaultCode_ss(int.from_bytes(msgdata[6:8], "little"))
    else:
        status1 = MotorFaultCode_ff.NONE
        status2 = MotorFaultCode_ss.NONE

    return FaultReport(
        fault_code=fault_code,
        in_backoff=in_backoff,
        valid_status=valid_status,
        mask=mask,
        STATUS1=status1,
        STATUS2=status2,
    )


def decode_parameter_response(msgdata: bytes) -> ParameterResponse:
    """Decode a parameter response frame.

    Payload interpretation follows the Rust reference:

    * successful read (``0x80``/``0x81`` + ``SUCCESS``) -> float32,
    * failed submit (``0x83`` + any error) -> :class:`FaultGroupBitmap`; the
      Rust reference only checks ``APPLY_READBACK_MISMATCH`` (``0x0B``) but its
      own test data feeds a bitmap payload together with ``0x0A``
      (``FLASH_SAVE_FAILED``), so every failed submit is exposed as a bitmap,
    * everything else -> the raw 4 payload bytes.

    Args:
        msgdata: Raw CAN data bytes of length CAN_DATA_LEN.

    Returns:
        The decoded parameter response.

    Raises:
        ValueError: The data length is not CAN_DATA_LEN.
    """
    if len(msgdata) != CAN_DATA_LEN:
        raise ValueError(f"msgdata should {CAN_DATA_LEN} bytes, but {len(msgdata)} bytes")

    raw_opcode = msgdata[0]
    raw_error = msgdata[1]
    raw_param = int.from_bytes(msgdata[2:4], "little")
    raw_value = bytes(msgdata[4:8])

    try:
        opcode: ParamRespOpcode | int = ParamRespOpcode(raw_opcode)
    except ValueError:
        opcode = raw_opcode

    try:
        error_code: ParamErrorCode | int = ParamErrorCode(raw_error)
    except ValueError:
        error_code = raw_error

    try:
        param_id: ParamId | int = ParamId(raw_param)
    except ValueError:
        param_id = raw_param

    value: float | FaultGroupBitmap | bytes
    if (
        opcode in (ParamRespOpcode.READ_EFFECTIVE, ParamRespOpcode.READ_TEMPORARY)
        and error_code == ParamErrorCode.SUCCESS
    ):
        value = struct.unpack("<f", raw_value)[0]
    elif opcode == ParamRespOpcode.SUBMIT and error_code != ParamErrorCode.SUCCESS:
        value = FaultGroupBitmap(int.from_bytes(raw_value, "little"))
    else:
        value = raw_value

    return ParameterResponse(
        opcode=opcode,
        error_code=error_code,
        param_id=param_id,
        value=value,
        raw=raw_value,
    )


def decode_by_frame_id(
    node_id: int, frame_id: int, msgdata: bytes
) -> StatusReport | FaultReport | ParameterResponse | None:
    """Decode a received frame according to its arbitration ID family.

    Args:
        node_id: ID of the motor the frame is attributed to.
        frame_id: Arbitration ID of the received frame.
        msgdata: Raw CAN data bytes of length CAN_DATA_LEN.

    Returns:
        The decoded report, or ``None`` if the frame family is unknown.

    Raises:
        ValueError: The data length is not CAN_DATA_LEN.
    """
    del node_id  # kept for logging/attribution at the call site
    kind = frame_kind(frame_id)
    if kind == "status":
        return decode_frame(msgdata)
    if kind == "fault":
        return decode_faultcode(msgdata)
    if kind == "parameter":
        return decode_parameter_response(msgdata)
    return None
