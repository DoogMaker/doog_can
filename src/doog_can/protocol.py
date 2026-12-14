"""Encode and decode FlowDrive CAN frames.

This module converts high-level commands and physical values into raw CAN
frames, and parses received feedback frames back into typed reports. Every
layout below is taken from ``CAN帧全解.md``; the byte numbers in the docstrings
use the same convention (byte0 is the first byte on the wire).

Encoding notes
--------------
* Command frames are returned with their **exact** DLC. Padding a command frame
  to 8 bytes makes the firmware drop it and bump ``fdcan_cmd_reject_count``.
* Floats are converted to integers with round-half-away-from-zero, matching the
  firmware's ``roundf``. Out-of-range or non-finite values raise ``ValueError``
  instead of silently saturating.
* Multi-byte fields are little endian, signed fields use two's complement.

Decoding notes
--------------
* Feedback frames are always 8 bytes, and the decoders enforce that.
* An enum value the firmware adds later is reported as a plain ``int`` instead
  of raising, so a single unexpected byte never kills the receive thread.
"""
import math
import struct
from dataclasses import dataclass

from .constants import (
    BOOTLOADER_MAGIC,
    BROADCAST_FRAME_ID,
    CAN_DATA_LEN,
    CMD_DLC,
    CMD_FRAME_ID_BASE,
    FAST_FRAME_ID_BASE,
    FEEDBACK_BOOT_DIAG_ID_BASE,
    FEEDBACK_BOOTLOADER_ID_BASE,
    FEEDBACK_FAULT_ID_BASE,
    FEEDBACK_INFO_ID_BASE,
    FEEDBACK_PARAM_ID_BASE,
    MIT_FRAME_ID_BASE,
    MIT_KD_LSB,
    MIT_KP_LSB,
    MIT_Q_LSB,
    MIT_TAU_LSB,
    MIT_V_LSB,
    NODE_ID_MAX,
    NODE_ID_MIN,
    SCALE_BUS_VOLTAGE,
    SCALE_FAST_POSITION,
    SCALE_FAST_TORQUE,
    SCALE_FAST_VELOCITY,
    SCALE_POSITION,
    SCALE_SPEED,
    SCALE_TEMPERATURE,
    SLOW_FLAG_ACTION_MASK,
    SLOW_FLAG_ACTION_SHIFT,
    SLOW_FRAME_ID_BASE,
    BootDiagCode,
    BootloaderRejectReason,
    CmdList,
    EstoAction,
    FaultCode,
    FaultFlag,
    FaultGroupBitmap,
    FaultMask,
    GEAR_RATIO,
    Mode,
    MotorFaultCode_ff,
    MotorFaultCode_ss,
    ParamAccess,
    ParamErrorCode,
    ParamId,
    ParamOpcode,
    ParamRespOpcode,
    ParamType,
    SafetyState,
    SlowFlag,
    param_spec,
)


class IDError(Exception):
    """Raised when a received CAN frame has an unexpected ID."""


# ---------------------------------------------------------------------------
# Feedback frame families
# ---------------------------------------------------------------------------
#: Mapping of arbitration ID base to the frame family it carries. Order is not
#: significant: no two bands overlap for ``node`` = 1..12.
_FEEDBACK_FAMILIES: tuple[tuple[int, str], ...] = (
    (FAST_FRAME_ID_BASE, "fast"),
    (SLOW_FRAME_ID_BASE, "slow"),
    (FEEDBACK_FAULT_ID_BASE, "fault"),
    (FEEDBACK_PARAM_ID_BASE, "parameter"),
    (FEEDBACK_INFO_ID_BASE, "info"),
    (FEEDBACK_BOOT_DIAG_ID_BASE, "boot_diag"),
    (FEEDBACK_BOOTLOADER_ID_BASE, "bootloader"),
)


# ---------------------------------------------------------------------------
# Reports
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class StatusReport:
    """Decoded fast status frame (``0x200 + node``, DLC 8).

    Attributes:
        safety: Safety state (byte0), ``SafetyState`` for the documented values.
        mode: Motion mode (byte1), ``Mode`` for the documented values.
        position: Output-side position in rad (byte2..3, 0.001 rad).
        velocity: Output-side velocity in rad/s (byte4..5, 0.01 rad/s).
        torque: Output-side estimated torque in Nm (byte6..7, 0.01 Nm).
    """
    safety: SafetyState | int
    mode: Mode | int
    position: float
    velocity: float
    torque: float


@dataclass(frozen=True)
class SlowStatusReport:
    """Decoded slow status frame (``0x280 + node``, DLC 8).

    The firmware only attaches this frame to a ``GET_STATUS`` response while a
    fault is latched.

    Attributes:
        bus_voltage: Bus voltage in V (byte0..1, 0.01 V).
        temperature: Coil temperature in degC (byte2..3, 0.1 degC).
        fault_code: Primary fault code (byte4), see :class:`FaultCode`.
        fault_mask: Latched fault bits (byte5..6), bit n = fault code n.
        recover_ready: Whether ``CLEAR_FAULT`` is allowed now (byte7 bit0).
        position_valid: Whether the position fields are meaningful (byte7 bit1).
        derating: Whether derating is active (byte7 bit2).
        safety_action: Safety action actually applied (byte7 bit4..5).
        flags: The raw byte7 value as a :class:`SlowFlag`.
    """
    bus_voltage: float
    temperature: float
    fault_code: FaultCode | int
    fault_mask: FaultMask
    recover_ready: bool
    position_valid: bool
    derating: bool
    safety_action: EstoAction | int
    flags: SlowFlag


@dataclass(frozen=True)
class FaultReport:
    """Decoded fault event frame (``0x300 + node``, DLC 8).

    Attributes:
        fault_code: Primary fault code (byte0).
        not_ready: The node is not in READY (byte1 bit0).
        driver_status_valid: ``STATUS1``/``STATUS2`` carry DRV8353 registers
            (byte1 bit1).
        flags: The raw byte1 value as a :class:`FaultFlag`.
        mask: Latched fault bits (byte2..3), bit n = fault code n.
        STATUS1: DRV8353 fault status register 1, zero when invalid.
        STATUS2: DRV8353 fault status register 2, zero when invalid.
    """
    fault_code: FaultCode | int
    not_ready: bool
    driver_status_valid: bool
    flags: FaultFlag
    mask: FaultMask
    STATUS1: MotorFaultCode_ff
    STATUS2: MotorFaultCode_ss


@dataclass(frozen=True)
class ParameterResponse:
    """Decoded parameter response frame (``0x400 + node``, DLC 8).

    Layout: ``[opcode | 0x80, param_error_t, id_lo, id_hi, value(4B)]``.

    Attributes:
        opcode: Echoed request opcode, ``ParamRespOpcode`` when known.
        error_code: Result code, ``ParamErrorCode`` when known.
        param_id: Parameter the response refers to, ``ParamId`` when known.
        value: ``float`` for a successful F32 transaction, ``int`` for a
            successful U32 transaction, :class:`FaultGroupBitmap` for a failed
            COMMIT, otherwise the raw 4 payload bytes.
        raw: The raw 4 payload bytes, always available.
    """
    opcode: ParamRespOpcode | int
    error_code: ParamErrorCode | int
    param_id: ParamId | int
    value: float | int | FaultGroupBitmap | bytes
    raw: bytes


@dataclass(frozen=True)
class InfoReport:
    """Decoded info response frame (``0x480 + node``, DLC 8).

    Attributes:
        node_id: Node the frame was received from (byte0).
        firmware_major: Firmware major version (byte2).
        hardware_version: Hardware version (byte3).
        capabilities: Capability bitmap (byte4), fixed ``0x0F`` today.
        protocol_version: Protocol version (byte5), ``0x01`` today.
        reserved: Byte1 and byte6..7, kept for diagnostics.
    """
    node_id: int
    firmware_major: int
    hardware_version: int
    capabilities: int
    protocol_version: int
    reserved: bytes


@dataclass(frozen=True)
class BootDiagReport:
    """Decoded boot diagnostic frame (``0x500 + node``, DLC 8).

    The diagnostic is a history of the current power cycle: it survives a fault
    recovery and is only cleared by a power cycle.

    Attributes:
        code: Boot diagnostic code (byte0), see :class:`BootDiagCode`.
        permanently_locked: Whether the node is permanently locked (byte1).
        motor_ready: Whether the motor stage passed self test (byte2).
        reserved: Byte3.
        detail: Code specific detail (byte4..7, u32 little endian). It is a
            grouped failure bitmap for ``PARAM_APPLY``, an ``HAL_StatusTypeDef``
            for the timer/ADC codes, and a ``DRV8353_SC_*`` bitmap for
            ``DRV_SELF_CHECK``.
    """
    code: BootDiagCode | int
    permanently_locked: bool
    motor_ready: bool
    reserved: int
    detail: int


@dataclass(frozen=True)
class BootloaderRejectReport:
    """Decoded ENTER_BOOTLOADER rejection frame (``0x580 + node``, DLC 8).

    A successful ENTER_BOOTLOADER is not acknowledged, so this frame only
    exists on failure.

    Attributes:
        command: Byte0, always ``CmdList.ENTER_BOOTLOADER`` (``0x0B``).
        reason: Rejection reason (byte1), see :class:`BootloaderRejectReason`.
        raw_reason: Byte1 as an integer, for unknown reasons.
        reserved: Byte2..7.
    """
    command: int
    reason: BootloaderRejectReason | int
    raw_reason: int
    reserved: bytes


@dataclass(frozen=True)
class MITCommand:
    """MIT frame fields, all expressed on the **motor shaft**."""
    q: float
    v: float
    kp: float
    kd: float
    tau: float


# ---------------------------------------------------------------------------
# Small helpers
# ---------------------------------------------------------------------------
def _round_half_away(value: float) -> int:
    """Round ``value`` to the nearest integer, halves away from zero.

    Rust's ``f32::round`` rounds half away from zero while Python's built-in
    ``round`` uses banker's rounding, so the two disagree on exact halves.
    """
    if value >= 0:
        return int(math.floor(value + 0.5))
    return int(math.ceil(value - 0.5))


def _to_int(value: float, factor: float, minimum: int, maximum: int, name: str) -> int:
    """Scale, round, and range-check a physical value for the wire.

    Args:
        value: Physical value to encode.
        factor: Multiplier applied before rounding (for scales expressed as an
            integer, e.g. ``10`` for 0.1 rad/s).
        minimum: Smallest allowed raw integer (inclusive).
        maximum: Largest allowed raw integer (inclusive).
        name: Field name used in the error message.

    Returns:
        The raw integer to put on the wire.

    Raises:
        ValueError: The value is not finite, or does not fit the field.
    """
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite, got {value!r}")
    raw = _round_half_away(value * factor)
    if not minimum <= raw <= maximum:
        raise ValueError(
            f"{name} out of range: {minimum / factor:.4f}..{maximum / factor:.4f}, "
            f"got {value}"
        )
    return raw


def _sign_extend(value: int, bits: int) -> int:
    """Interpret the low ``bits`` of ``value`` as a two's complement integer."""
    sign_bit = 1 << (bits - 1)
    return (value & (sign_bit - 1)) - (value & sign_bit)


def _u16(data: bytes) -> int:
    """Read an unsigned little-endian 16-bit integer."""
    return int.from_bytes(data, "little", signed=False)


def _i16(data: bytes) -> int:
    """Read a signed little-endian 16-bit integer."""
    return int.from_bytes(data, "little", signed=True)


def _u32(data: bytes) -> int:
    """Read an unsigned little-endian 32-bit integer."""
    return int.from_bytes(data, "little", signed=False)


def _enum_or_value(enum_cls, value: int):
    """Return ``enum_cls(value)``, or the raw ``value`` when it is not defined."""
    try:
        return enum_cls(value)
    except ValueError:
        return value


def _check_node_id(node_id: int) -> None:
    """Validate that a node ID is within the supported range.

    Raises:
        ValueError: The node ID is outside [NODE_ID_MIN, NODE_ID_MAX].
    """
    if not NODE_ID_MIN <= node_id <= NODE_ID_MAX:
        raise ValueError(
            f"node out of range: {NODE_ID_MIN}-{NODE_ID_MAX}, got {node_id}"
        )


def _command_frame(node_id: int, cmd: CmdList, payload: bytes) -> tuple[int, bytes]:
    """Assemble a command frame and assert its DLC matches :data:`CMD_DLC`."""
    frame_id = cmd_frame_id(node_id)
    data = bytes([int(cmd)]) + payload
    expected = CMD_DLC[cmd]
    if len(data) != expected:
        raise ValueError(f"{cmd.name} frame must be {expected} bytes, got {len(data)}")
    return frame_id, data


def _require_feedback(data: bytes, what: str) -> bytes:
    """Validate the length of a received feedback payload."""
    if len(data) != CAN_DATA_LEN:
        raise ValueError(f"{what} frame must be {CAN_DATA_LEN} bytes, got {len(data)}")
    return bytes(data)


# ---------------------------------------------------------------------------
# Arbitration ID helpers
# ---------------------------------------------------------------------------
def cmd_frame_id(node_id: int) -> int:
    """Return the arbitration ID of a command frame for a node (``0x100 + n``)."""
    _check_node_id(node_id)
    return CMD_FRAME_ID_BASE + node_id


def mit_frame_id(node_id: int) -> int:
    """Return the arbitration ID of an MIT data frame for a node (``0x110 + n``)."""
    _check_node_id(node_id)
    return MIT_FRAME_ID_BASE + node_id


def fast_frame_id(node_id: int) -> int:
    """Return the arbitration ID of fast status frames (``0x200 + n``)."""
    _check_node_id(node_id)
    return FAST_FRAME_ID_BASE + node_id


def slow_frame_id(node_id: int) -> int:
    """Return the arbitration ID of slow status frames (``0x280 + n``)."""
    _check_node_id(node_id)
    return SLOW_FRAME_ID_BASE + node_id


def fault_frame_id(node_id: int) -> int:
    """Return the arbitration ID of fault event frames (``0x300 + n``)."""
    _check_node_id(node_id)
    return FEEDBACK_FAULT_ID_BASE + node_id


def param_frame_id(node_id: int) -> int:
    """Return the arbitration ID of parameter responses (``0x400 + n``)."""
    _check_node_id(node_id)
    return FEEDBACK_PARAM_ID_BASE + node_id


def info_frame_id(node_id: int) -> int:
    """Return the arbitration ID of info responses (``0x480 + n``)."""
    _check_node_id(node_id)
    return FEEDBACK_INFO_ID_BASE + node_id


def boot_diag_frame_id(node_id: int) -> int:
    """Return the arbitration ID of boot diagnostic frames (``0x500 + n``)."""
    _check_node_id(node_id)
    return FEEDBACK_BOOT_DIAG_ID_BASE + node_id


def bootloader_frame_id(node_id: int) -> int:
    """Return the arbitration ID of bootloader rejection frames (``0x580 + n``)."""
    _check_node_id(node_id)
    return FEEDBACK_BOOTLOADER_ID_BASE + node_id


# Legacy alias: the pre-0.4 protocol only had one 0x200 status family.
feedback_frame_id = fast_frame_id
feedback_fault_id = fault_frame_id
feedback_param_id = param_frame_id


def frame_kind(frame_id: int) -> str | None:
    """Classify a received arbitration ID.

    Args:
        frame_id: Arbitration ID of a received frame.

    Returns:
        One of ``"fast"``, ``"slow"``, ``"fault"``, ``"parameter"``, ``"info"``,
        ``"boot_diag"``, ``"bootloader"``, or ``None`` for an unrelated ID.
    """
    for base, kind in _FEEDBACK_FAMILIES:
        if base + NODE_ID_MIN <= frame_id <= base + NODE_ID_MAX:
            return kind
    return None


# ---------------------------------------------------------------------------
# Command frames (host -> node)
# ---------------------------------------------------------------------------
def build_set_mode_frame(node_id: int, mode: int) -> tuple[int, bytes]:
    """Build SET_MODE: DLC 2, ``01 <mode>``."""
    return _command_frame(node_id, CmdList.SET_MODE, bytes([int(Mode(mode))]))


def build_set_speed_frame(node_id: int, speed: float) -> tuple[int, bytes]:
    """Build SET_SPEED: DLC 3, ``02 <i16 0.1 rad/s>``, output side.

    The firmware clamps the decoded command to +-16 rad/s on the output side
    (``+-200 rad/s`` on the motor shaft), so any value inside the int16 range is
    accepted here. Use :data:`doog_can.constants.SPEED_LIMIT_OUTPUT` when you
    want to reject unachievable targets on the host.
    """
    raw = _to_int(speed, SCALE_SPEED, -32768, 32767, "speed")
    return _command_frame(
        node_id, CmdList.SET_SPEED, raw.to_bytes(2, "little", signed=True)
    )


def build_set_position_frame(node_id: int, position: float) -> tuple[int, bytes]:
    """Build SET_POSITION: DLC 5, ``03 <i32 0.0001 rad>``, output side.

    The firmware clamps to the configured soft limits (default +-3.14159 rad).
    """
    raw = _to_int(position, SCALE_POSITION, -2147483648, 2147483647, "position")
    return _command_frame(
        node_id, CmdList.SET_POSITION, raw.to_bytes(4, "little", signed=True)
    )


def build_set_estop_frame(node_id: int, action: int = EstoAction.DAMP) -> tuple[int, bytes]:
    """Build SET_ESTOP: DLC 2, ``04 <action>`` (0 DAMP / 1 COAST / 2 BRAKE)."""
    return _command_frame(node_id, CmdList.SET_ESTOP, bytes([int(EstoAction(action))]))


def build_set_node_id_frame(node_id: int, new_node_id: int) -> tuple[int, bytes]:
    """Build SET_NODE_ID: DLC 2, ``05 <new node>``.

    Raises:
        ValueError: Either node ID is outside 1..12.
    """
    _check_node_id(new_node_id)
    return _command_frame(node_id, CmdList.SET_NODE_ID, bytes([new_node_id]))


def build_clear_fault_frame(node_id: int) -> tuple[int, bytes]:
    """Build CLEAR_FAULT: DLC 1, ``06``.

    The firmware only accepts it in DAMPING with ``recover_ready`` set.
    """
    return _command_frame(node_id, CmdList.CLEAR_FAULT, b"")


def build_get_status_frame(node_id: int) -> tuple[int, bytes]:
    """Build GET_STATUS: DLC 1, ``07``.

    The reply is a fast status frame, plus a slow status frame while a fault is
    latched. This is also the frame that refreshes the comm-alive watchdog.
    """
    return _command_frame(node_id, CmdList.GET_STATUS, b"")


def build_get_info_frame(node_id: int) -> tuple[int, bytes]:
    """Build GET_INFO: DLC 1, ``09``; the reply arrives on ``0x480 + n``."""
    return _command_frame(node_id, CmdList.GET_INFO, b"")


def build_get_boot_diag_frame(node_id: int) -> tuple[int, bytes]:
    """Build GET_BOOT_DIAG: DLC 1, ``0A``; the reply arrives on ``0x500 + n``."""
    return _command_frame(node_id, CmdList.GET_BOOT_DIAG, b"")


def build_enter_bootloader_frame(node_id: int) -> tuple[int, bytes]:
    """Build ENTER_BOOTLOADER: DLC 5, ``0B 46 4C 55 50`` ("FLUP").

    There is no success acknowledgement; a refusal arrives on ``0x580 + n``.
    """
    return _command_frame(node_id, CmdList.ENTER_BOOTLOADER, BOOTLOADER_MAGIC)


def build_broadcast_frame(data: bytes = b"\x00" * CAN_DATA_LEN) -> tuple[int, bytes]:
    """Build the reserved broadcast frame (ID ``0x080``).

    The firmware ignores it completely: no action and no comm-alive refresh.

    Args:
        data: 1..8 payload bytes.

    Raises:
        ValueError: The payload length is outside 1..8.
    """
    if not 1 <= len(data) <= CAN_DATA_LEN:
        raise ValueError(f"broadcast payload must be 1..{CAN_DATA_LEN} bytes, got {len(data)}")
    return BROADCAST_FRAME_ID, bytes(data)


def build_mit_frame(
    node_id: int,
    q: float,
    v: float,
    kp: float,
    kd: float,
    tau: float,
) -> tuple[int, bytes]:
    """Build an MIT data frame: DLC 8, no command byte, ``0x110 + node``.

    The eight bytes are one little-endian ``uint64`` with the fields packed
    LSB first:

    =========  ======  =======  =======================  =====================
    Bits       Field   Type     LSB                      Encodable range
    =========  ======  =======  =======================  =====================
    0..15      q_des   int16    0.00125 rad               -40.96 .. 40.95875
    16..27     v_des   int12    0.1 rad/s                 -204.8 .. 204.7
    28..39     kp      uint12   0.001 Nm/rad              0 .. 4.095
    40..51     kd      uint12   0.0001 Nm*s/rad           0 .. 0.4095
    52..63     tau_ff  int12    0.001 Nm                  -2.048 .. 2.047
    =========  ======  =======  =======================  =====================

    All fields are on the **motor shaft**. Use :func:`output_to_motor_axis` to
    convert output-side gains and torque.

    Raises:
        ValueError: A value is out of range for its field.
    """
    q_raw = _to_int(q, 1 / MIT_Q_LSB, -32768, 32767, "q")
    v_raw = _to_int(v, 1 / MIT_V_LSB, -2048, 2047, "v")
    kp_raw = _to_int(kp, 1 / MIT_KP_LSB, 0, 4095, "kp")
    kd_raw = _to_int(kd, 1 / MIT_KD_LSB, 0, 4095, "kd")
    tau_raw = _to_int(tau, 1 / MIT_TAU_LSB, -2048, 2047, "tau")

    packed = (
        (q_raw & 0xFFFF)
        | ((v_raw & 0xFFF) << 16)
        | ((kp_raw & 0xFFF) << 28)
        | ((kd_raw & 0xFFF) << 40)
        | ((tau_raw & 0xFFF) << 52)
    )
    return mit_frame_id(node_id), packed.to_bytes(CAN_DATA_LEN, "little")


def check_param_value(param_id: int, value: float) -> None:
    """Validate a parameter write against the documented table.

    Args:
        param_id: Parameter identifier.
        value: Value the caller wants to write.

    Raises:
        ValueError: The parameter is unknown, read-only over CAN, has a
            different type, or the value is outside its documented range.
    """
    spec = param_spec(param_id)
    if spec is None:
        raise ValueError(f"unknown parameter id {int(param_id):#06x}")
    if spec.access is ParamAccess.READ_ONLY:
        raise ValueError(
            f"{spec.name} is read-only over CAN (use SET_NODE_ID for node_id)"
        )
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{spec.name} must be a finite number, got {value!r}")
    if spec.type is ParamType.U32 and float(value) != int(value):
        raise ValueError(f"{spec.name} is an integer parameter, got {value!r}")
    if not spec.minimum <= value <= spec.maximum:
        raise ValueError(
            f"{spec.name} out of range: {spec.minimum}..{spec.maximum}"
            f"{' ' + spec.unit if spec.unit else ''}, got {value}"
        )


def _encode_param_value(spec_type: ParamType, value: float) -> bytes:
    """Encode a parameter value as f32 or u32, little endian."""
    if spec_type is ParamType.U32:
        as_int = _round_half_away(float(value))
        if not 0 <= as_int <= 0xFFFFFFFF:
            raise ValueError(f"u32 parameter out of range, got {value}")
        return as_int.to_bytes(4, "little")
    try:
        return struct.pack("<f", float(value))
    except (OverflowError, struct.error) as exc:
        raise ValueError(f"value out of float32 range: {value}") from exc


def _param_id_bytes(param_id: int) -> bytes:
    """Encode a parameter identifier as two little-endian bytes.

    Raises:
        ValueError: The identifier does not fit an unsigned 16-bit field.
    """
    value = int(param_id)
    if not 0 <= value <= 0xFFFF:
        raise ValueError(f"parameter id out of range: 0-65535, got {param_id}")
    return value.to_bytes(2, "little")


def build_param_frame(
    node_id: int,
    opcode: int,
    param_id: int | None = None,
    value: float | None = None,
    param_type: ParamType | int | None = None,
    validate: bool = False,
) -> tuple[int, bytes]:
    """Build a SET_PARAM transaction frame.

    Layout: ``08 <opcode> <id_lo> <id_hi> [value(4B)]``. Reads, COMMIT and SAVE
    are 4 bytes; WRITE is 8 bytes.

    Args:
        node_id: Target node.
        opcode: Operation from :class:`ParamOpcode`.
        param_id: Parameter identifier, required by GET_ACTIVE/GET_STAGE/WRITE
            and forbidden (or 0) for COMMIT/SAVE.
        value: New value, required by WRITE only.
        param_type: Override the wire type of the value. Defaults to the
            documented type of ``param_id``, or F32 for an unknown parameter.
        validate: Check access and range with :func:`check_param_value` before
            encoding. Off by default so that the failure cases documented in
            ``CAN帧全解.md`` can still be reproduced on purpose.

    Returns:
        A tuple of the arbitration ID and the exact-length CAN data bytes.

    Raises:
        ValueError: The opcode/parameter/value combination is invalid, or a
            validated value is not writable.
    """
    op = ParamOpcode(opcode)
    frame_id = cmd_frame_id(node_id)

    if op in (ParamOpcode.GET_ACTIVE, ParamOpcode.GET_STAGE):
        if param_id is None:
            raise ValueError(f"{op.name} needs a parameter id")
        if value is not None:
            raise ValueError(f"{op.name} does not carry a value")
        return frame_id, bytes([CmdList.SET_PARAM, op]) + _param_id_bytes(param_id)

    if op is ParamOpcode.WRITE:
        if param_id is None or value is None:
            raise ValueError("WRITE needs both a parameter id and a value")
        if validate:
            check_param_value(param_id, value)
        spec = param_spec(param_id)
        if param_type is not None:
            wire_type = ParamType(param_type)
        elif spec is not None:
            wire_type = spec.type
        else:
            wire_type = ParamType.F32
        data = bytearray([CmdList.SET_PARAM, op]) + _param_id_bytes(param_id)
        data += _encode_param_value(wire_type, value)
        return frame_id, bytes(data)

    # COMMIT / SAVE act on the whole staged image, the id field must be zero.
    if param_id not in (None, 0):
        raise ValueError(f"{op.name} acts on the whole image, parameter id must be 0")
    if value is not None:
        raise ValueError(f"{op.name} does not carry a value")
    return frame_id, bytes([CmdList.SET_PARAM, op, 0x00, 0x00])


def build_frame(node_id: int, cmd: int, value: float = 0) -> tuple[int, bytes]:
    """Build a command frame from a command code and a single value.

    Convenience wrapper used by the keep-alive loop and by callers that drive
    commands from configuration. Commands that need more than one argument
    (SET_PARAM) or a magic payload (ENTER_BOOTLOADER) have dedicated builders.

    Raises:
        ValueError: The command is unknown or needs a dedicated builder, or the
            value does not fit the field.
    """
    cmd = CmdList(cmd)
    match cmd:
        case CmdList.SET_MODE:
            return build_set_mode_frame(node_id, int(value))
        case CmdList.SET_SPEED:
            return build_set_speed_frame(node_id, value)
        case CmdList.SET_POSITION:
            return build_set_position_frame(node_id, value)
        case CmdList.SET_ESTOP:
            return build_set_estop_frame(node_id, int(value))
        case CmdList.SET_NODE_ID:
            return build_set_node_id_frame(node_id, int(value))
        case CmdList.CLEAR_FAULT:
            return build_clear_fault_frame(node_id)
        case CmdList.GET_STATUS:
            return build_get_status_frame(node_id)
        case CmdList.GET_INFO:
            return build_get_info_frame(node_id)
        case CmdList.GET_BOOT_DIAG:
            return build_get_boot_diag_frame(node_id)
        case CmdList.ENTER_BOOTLOADER:
            return build_enter_bootloader_frame(node_id)
        case _:
            raise ValueError(f"use build_param_frame() for {cmd.name}")


# ---------------------------------------------------------------------------
# Axis conversion helpers for MIT frames
# ---------------------------------------------------------------------------
def output_to_motor_axis(
    q: float,
    v: float,
    kp: float,
    kd: float,
    tau: float,
    gear_ratio: float = GEAR_RATIO,
) -> MITCommand:
    """Convert output-side MIT values to the motor-shaft values on the wire.

    ``q_motor = q_out * ratio``, ``v_motor = v_out * ratio``,
    ``kp_motor = kp_out / ratio**2``, ``kd_motor = kd_out / ratio**2``, and
    ``tau_motor = tau_out / ratio``.
    """
    squared = gear_ratio * gear_ratio
    return MITCommand(
        q=q * gear_ratio,
        v=v * gear_ratio,
        kp=kp / squared,
        kd=kd / squared,
        tau=tau / gear_ratio,
    )


def motor_to_output_axis(
    q: float,
    v: float,
    kp: float,
    kd: float,
    tau: float,
    gear_ratio: float = GEAR_RATIO,
) -> MITCommand:
    """Convert motor-shaft MIT values back to the output side."""
    squared = gear_ratio * gear_ratio
    return MITCommand(
        q=q / gear_ratio,
        v=v / gear_ratio,
        kp=kp * squared,
        kd=kd * squared,
        tau=tau * gear_ratio,
    )


# ---------------------------------------------------------------------------
# Decoders (node -> host)
# ---------------------------------------------------------------------------
def decode_fast_status(msgdata: bytes | bytearray) -> StatusReport:
    """Decode a fast status frame (``0x200 + node``, DLC 8).

    Byte layout::

        byte0     safety state        (0 READY / 1 DAMPING / 2 FAULT / 3 RECOVERING)
        byte1     motion mode         (0 IDLE / 1 SPEED / 2 POSITION / 3 MIT)
        byte2..3  position  i16      0.001 rad, output side
        byte4..5  velocity  i16      0.01 rad/s, output side
        byte6..7  torque    i16      0.01 Nm, output side estimate

    The position field is 0 whenever the slow status reports the position
    feedback as invalid.

    Raises:
        ValueError: The payload is not 8 bytes.
    """
    data = _require_feedback(msgdata, "fast status")
    return StatusReport(
        safety=_enum_or_value(SafetyState, data[0]),
        mode=_enum_or_value(Mode, data[1]),
        position=_i16(data[2:4]) / SCALE_FAST_POSITION,
        velocity=_i16(data[4:6]) / SCALE_FAST_VELOCITY,
        torque=_i16(data[6:8]) / SCALE_FAST_TORQUE,
    )


def decode_slow_status(msgdata: bytes | bytearray) -> SlowStatusReport:
    """Decode a slow status frame (``0x280 + node``, DLC 8).

    Byte layout::

        byte0..1  bus voltage       u16  0.01 V
        byte2..3  coil temperature  i16  0.1 degC
        byte4     fault code        u8
        byte5..6  fault mask        u16  bit n = fault code n
        byte7     flags             bit0 recover_ready, bit1 position valid,
                                  bit2 derating, bit4..5 applied safety action

    Raises:
        ValueError: The payload is not 8 bytes.
    """
    data = _require_feedback(msgdata, "slow status")
    flags = SlowFlag(data[7])
    return SlowStatusReport(
        bus_voltage=_u16(data[0:2]) / SCALE_BUS_VOLTAGE,
        temperature=_i16(data[2:4]) / SCALE_TEMPERATURE,
        fault_code=_enum_or_value(FaultCode, data[4]),
        fault_mask=FaultMask(_u16(data[5:7])),
        recover_ready=bool(flags & SlowFlag.RECOVER_READY),
        position_valid=bool(flags & SlowFlag.POSITION_VALID),
        derating=bool(flags & SlowFlag.DERATING),
        safety_action=_enum_or_value(
            EstoAction,
            (int(flags) & SLOW_FLAG_ACTION_MASK) >> SLOW_FLAG_ACTION_SHIFT,
        ),
        flags=flags,
    )


def decode_fault(msgdata: bytes | bytearray) -> FaultReport:
    """Decode a fault event frame (``0x300 + node``, DLC 8).

    Byte layout::

        byte0     fault code
        byte1     flags  bit0 not READY, bit1 DRV8353 registers valid
        byte2..3  fault mask  bit n = fault code n
        byte4..5  STATUS1 (DRV8353), only valid when byte1 bit1 is set
        byte6..7  STATUS2 (DRV8353), only valid when byte1 bit1 is set

    Raises:
        ValueError: The payload is not 8 bytes.
    """
    data = _require_feedback(msgdata, "fault")
    flags = FaultFlag(data[1])
    valid = bool(flags & FaultFlag.DRIVER_STATUS_VALID)
    return FaultReport(
        fault_code=_enum_or_value(FaultCode, data[0]),
        not_ready=bool(flags & FaultFlag.NOT_READY),
        driver_status_valid=valid,
        flags=flags,
        mask=FaultMask(_u16(data[2:4])),
        STATUS1=MotorFaultCode_ff(_u16(data[4:6])) if valid else MotorFaultCode_ff.NONE,
        STATUS2=MotorFaultCode_ss(_u16(data[6:8])) if valid else MotorFaultCode_ss.NONE,
    )


def decode_parameter_response(msgdata: bytes | bytearray) -> ParameterResponse:
    """Decode a parameter response frame (``0x400 + node``, DLC 8).

    Layout: ``[opcode | 0x80, param_error_t, id_lo, id_hi, value(4B)]``.

    The value is interpreted by parameter type when the frame is a successful
    transaction, as a :class:`FaultGroupBitmap` when a COMMIT failed, and kept
    as raw bytes otherwise.

    Raises:
        ValueError: The payload is not 8 bytes.
    """
    data = _require_feedback(msgdata, "parameter response")

    raw_opcode = data[0]
    raw_error = data[1]
    raw_param = _u16(data[2:4])
    raw_value = bytes(data[4:8])

    opcode = _enum_or_value(ParamRespOpcode, raw_opcode)
    error_code = _enum_or_value(ParamErrorCode, raw_error)
    param_id = _enum_or_value(ParamId, raw_param)

    spec = param_spec(raw_param)
    value: float | int | FaultGroupBitmap | bytes
    if error_code != ParamErrorCode.OK and opcode == ParamRespOpcode.COMMIT:
        value = FaultGroupBitmap(_u32(raw_value))
    elif error_code == ParamErrorCode.OK:
        if spec is not None and spec.type is ParamType.U32:
            value = _u32(raw_value)
        elif spec is not None:
            value = struct.unpack("<f", raw_value)[0]
        elif opcode in (ParamRespOpcode.COMMIT, ParamRespOpcode.SAVE):
            # The id field of COMMIT/SAVE is always 0; the echoed value is the
            # (usually zero) transaction result.
            value = _u32(raw_value)
        else:
            value = raw_value
    else:
        value = raw_value

    return ParameterResponse(
        opcode=opcode,
        error_code=error_code,
        param_id=param_id,
        value=value,
        raw=raw_value,
    )


def decode_info(msgdata: bytes | bytearray) -> InfoReport:
    """Decode an info response frame (``0x480 + node``, DLC 8).

    Byte layout::

        byte0     node id
        byte1     always 0
        byte2     firmware major version
        byte3     hardware version
        byte4     capability bits, fixed 0x0F
        byte5     protocol version, 0x01
        byte6..7  reserved

    Raises:
        ValueError: The payload is not 8 bytes.
    """
    data = _require_feedback(msgdata, "info")
    return InfoReport(
        node_id=data[0],
        firmware_major=data[2],
        hardware_version=data[3],
        capabilities=data[4],
        protocol_version=data[5],
        reserved=bytes([data[1]]) + bytes(data[6:8]),
    )


def decode_boot_diag(msgdata: bytes | bytearray) -> BootDiagReport:
    """Decode a boot diagnostic frame (``0x500 + node``, DLC 8).

    Byte layout::

        byte0     diagnostic code (0 OK .. 7 DRV_SELF_CHECK)
        byte1     permanently locked flag
        byte2     motor_ready
        byte3     reserved, always 0
        byte4..7  detail, u32 little endian

    Raises:
        ValueError: The payload is not 8 bytes.
    """
    data = _require_feedback(msgdata, "boot diagnostic")
    return BootDiagReport(
        code=_enum_or_value(BootDiagCode, data[0]),
        permanently_locked=bool(data[1]),
        motor_ready=bool(data[2]),
        reserved=data[3],
        detail=_u32(data[4:8]),
    )


def decode_bootloader_reject(msgdata: bytes | bytearray) -> BootloaderRejectReport:
    """Decode an ENTER_BOOTLOADER rejection frame (``0x580 + node``, DLC 8).

    Byte layout::

        byte0     command, always 0x0B
        byte1     rejection reason (1 state not allowed, 2 backup register)
        byte2..7  zero

    Raises:
        ValueError: The payload is not 8 bytes.
    """
    data = _require_feedback(msgdata, "bootloader rejection")
    return BootloaderRejectReport(
        command=data[0],
        reason=_enum_or_value(BootloaderRejectReason, data[1]),
        raw_reason=data[1],
        reserved=bytes(data[2:8]),
    )


def decode_mit(msgdata: bytes | bytearray) -> MITCommand:
    """Decode an MIT data frame (``0x110 + node``, DLC 8) back to its fields.

    The fields are the motor-shaft values that were on the wire; use
    :func:`motor_to_output_axis` to bring them to the output side.
    """
    data = _require_feedback(msgdata, "MIT")
    packed = int.from_bytes(data, "little")
    return MITCommand(
        q=_sign_extend(packed & 0xFFFF, 16) * MIT_Q_LSB,
        v=_sign_extend((packed >> 16) & 0xFFF, 12) * MIT_V_LSB,
        kp=((packed >> 28) & 0xFFF) * MIT_KP_LSB,
        kd=((packed >> 40) & 0xFFF) * MIT_KD_LSB,
        tau=_sign_extend((packed >> 52) & 0xFFF, 12) * MIT_TAU_LSB,
    )


def decode_by_frame_id(
    node_id: int,
    frame_id: int,
    msgdata: bytes | bytearray,
) -> (
    StatusReport
    | SlowStatusReport
    | FaultReport
    | ParameterResponse
    | InfoReport
    | BootDiagReport
    | BootloaderRejectReport
    | None
):
    """Decode a received frame according to its arbitration ID family.

    Args:
        node_id: Node the frame is attributed to (kept for logging at the call
            site; the payload carries the node for info frames).
        frame_id: Arbitration ID of the received frame.
        msgdata: Raw CAN data bytes.

    Returns:
        The decoded report, or ``None`` when the ID belongs to no known family.

    Raises:
        ValueError: The payload length is wrong for the frame family.
    """
    del node_id  # attribution only, see the docstring
    kind = frame_kind(frame_id)
    match kind:
        case "fast":
            return decode_fast_status(msgdata)
        case "slow":
            return decode_slow_status(msgdata)
        case "fault":
            return decode_fault(msgdata)
        case "parameter":
            return decode_parameter_response(msgdata)
        case "info":
            return decode_info(msgdata)
        case "boot_diag":
            return decode_boot_diag(msgdata)
        case "bootloader":
            return decode_bootloader_reject(msgdata)
        case _:
            return None


# Legacy names from the pre-0.4 protocol.
decode_frame = decode_fast_status
decode_faultcode = decode_fault
