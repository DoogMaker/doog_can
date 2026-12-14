"""Define constants and enumerations for the FlowDrive CAN protocol.

This module is the single source of truth for the wire protocol described in
``CAN帧全解.md`` (classic CAN, 1 Mbps, standard 11-bit IDs, ``node`` = 1..12).
Multi-byte fields are little endian (low byte first) and signed values use two's
complement.

Two rules come straight from the firmware and are easy to get wrong:

* **The DLC must match exactly.** Every command frame has a fixed length
  (:data:`CMD_DLC`); a frame with the wrong length is silently dropped and the
  firmware increments ``fdcan_cmd_reject_count``. Never pad a command frame to
  8 bytes, e.g. ``SET_POSITION`` is 5 bytes and 8 bytes is rejected.
* **Feedback frames are always 8 bytes**, so the decoders in
  :mod:`doog_can.protocol` require exactly :data:`CAN_DATA_LEN` bytes.
"""
from dataclasses import dataclass
from enum import IntEnum, IntFlag

# ---------------------------------------------------------------------------
# Frame arbitration IDs
# ---------------------------------------------------------------------------
# Reserved broadcast frame. The firmware ignores it: no action, no comm-alive
# refresh. Only useful as a bus "hello" or for scope triggering.
BROADCAST_FRAME_ID: int = 0x080
# Base arbitration ID for outgoing command frames (0x100 + node).
CMD_FRAME_ID_BASE: int = 0x100
# Base arbitration ID for outgoing MIT data frames (0x110 + node).
MIT_FRAME_ID_BASE: int = 0x110
# Base arbitration ID for fast status frames (0x200 + node), GET_STATUS reply.
FAST_FRAME_ID_BASE: int = 0x200
# Base arbitration ID for slow status frames (0x280 + node), sent with
# GET_STATUS only while a fault is latched.
SLOW_FRAME_ID_BASE: int = 0x280
# Base arbitration ID for fault event frames (0x300 + node), pushed on a new
# fault or a newly set fault bit, retried at most every 100 ms while failing.
FEEDBACK_FAULT_ID_BASE: int = 0x300
# Base arbitration ID for parameter response frames (0x400 + node).
FEEDBACK_PARAM_ID_BASE: int = 0x400
# Base arbitration ID for info response frames (0x480 + node), GET_INFO reply.
FEEDBACK_INFO_ID_BASE: int = 0x480
# Base arbitration ID for boot diagnostic replies (0x500 + node),
# GET_BOOT_DIAG reply.
FEEDBACK_BOOT_DIAG_ID_BASE: int = 0x500
# Base arbitration ID for ENTER_BOOTLOADER rejection replies (0x580 + node).
# Entering the bootloader is never acknowledged on success.
FEEDBACK_BOOTLOADER_ID_BASE: int = 0x580

# Legacy alias kept for call sites written against the pre-0.4 protocol, where
# there was a single 0x200 status family.
FEEDBACK_FRAME_ID_BASE: int = FAST_FRAME_ID_BASE

# Minimum valid motor node ID.
NODE_ID_MIN: int = 1
# Maximum valid motor node ID.
NODE_ID_MAX: int = 12
# Length in bytes of every feedback data field.
CAN_DATA_LEN: int = 8

# CAN bus bitrate in bits per second.
CAN_BITRATE_BPS: int = 1_000_000

# Communication timeout in milliseconds used by the firmware watchdog.
COMM_TIMEOUT_MS: float = 20.0

# ---------------------------------------------------------------------------
# Keep-alive timing
# ---------------------------------------------------------------------------
# Heartbeat interval of every single node, independent of how many nodes are
# kept alive. GET_STATUS is the frame that refreshes the firmware watchdog.
ALIVE_TIMEOUT_MS: int = 15
# Tick of the keep-alive scheduling loop.
KEEPALIVE_TICK_MS: int = 2
# Initial start offset per node id, so nodes do not all fire in the same tick.
KEEPALIVE_INIT_STAGGER_MS: int = 1

# ---------------------------------------------------------------------------
# Scale factors and physical limits
# ---------------------------------------------------------------------------
# SET_SPEED: int16, 0.1 rad/s, output side.
SCALE_SPEED: int = 10
# SET_POSITION: int32, 0.0001 rad, output side.
SCALE_POSITION: int = 10000

# Fast status: position 0.001 rad, velocity 0.01 rad/s, torque 0.01 Nm.
SCALE_FAST_POSITION: int = 1000
SCALE_FAST_VELOCITY: int = 100
SCALE_FAST_TORQUE: int = 100

# Slow status: bus voltage 0.01 V, coil temperature 0.1 degC.
SCALE_BUS_VOLTAGE: int = 100
SCALE_TEMPERATURE: int = 10

# Driver-side clamps applied after decoding a SET_SPEED command: the firmware
# multiplies by the gear ratio and clamps to +-200 rad/s on the motor shaft.
SPEED_LIMIT_OUTPUT: float = 16.0
# Default soft limits for SET_POSITION, in rad on the output side.
SOFT_LIMIT_DEFAULT_MIN: float = -3.14159
SOFT_LIMIT_DEFAULT_MAX: float = 3.14159
# Output-side to motor-shaft gear ratio.
GEAR_RATIO: float = 12.5

# MIT frame field LSBs, all expressed on the motor shaft.
MIT_Q_LSB: float = 0.00125
MIT_V_LSB: float = 0.1
MIT_KP_LSB: float = 0.001
MIT_KD_LSB: float = 0.0001
MIT_TAU_LSB: float = 0.001

# GET_INFO / boot diagnostic constants reported by the current firmware.
FIRMWARE_MAJOR_VERSION: int = 1
HARDWARE_VERSION: int = 1
PROTOCOL_VERSION: int = 1
# Capability bits are reported as a fixed mask today; bit meanings are not part
# of the documented protocol yet.
CAPABILITY_ALL: int = 0x0F

# Magic payload of ENTER_BOOTLOADER ("FLUP").
BOOTLOADER_MAGIC: bytes = b"FLUP"


class CmdList(IntEnum):
    """Command codes carried in byte0 of a command frame (0x100 + node).

    ``SET_PARAM`` is a parameter transaction whose layout is described by
    :class:`ParamOpcode`; ``ENTER_BOOTLOADER`` carries :data:`BOOTLOADER_MAGIC`
    and is never acknowledged on success.
    """
    SET_MODE            = 0x01
    SET_SPEED           = 0x02
    SET_POSITION        = 0x03
    SET_ESTOP           = 0x04
    SET_NODE_ID         = 0x05
    CLEAR_FAULT         = 0x06
    GET_STATUS          = 0x07
    SET_PARAM           = 0x08
    GET_INFO            = 0x09
    GET_BOOT_DIAG       = 0x0A
    ENTER_BOOTLOADER    = 0x0B


#: Exact DLC of every command frame. ``SET_PARAM`` is variable (4 or 8) and is
#: therefore not listed.
CMD_DLC: dict[CmdList, int] = {
    CmdList.SET_MODE: 2,
    CmdList.SET_SPEED: 3,
    CmdList.SET_POSITION: 5,
    CmdList.SET_ESTOP: 2,
    CmdList.SET_NODE_ID: 2,
    CmdList.CLEAR_FAULT: 1,
    CmdList.GET_STATUS: 1,
    CmdList.GET_INFO: 1,
    CmdList.GET_BOOT_DIAG: 1,
    CmdList.ENTER_BOOTLOADER: 5,
}


class Mode(IntEnum):
    """Motion mode (SET_MODE payload and fast status byte1)."""
    IDLE        = 0
    SPEED       = 1
    POSITION    = 2
    MIT         = 3


class SafetyState(IntEnum):
    """Safety state reported in byte0 of the fast status frame."""
    READY       = 0
    DAMPING     = 1
    FAULT       = 2
    RECOVERING  = 3


class EstoAction(IntEnum):
    """Emergency-stop action, shared by SET_ESTOP and the slow status flags."""
    DAMP        = 0
    COAST       = 1
    BRAKE       = 2


# ---------------------------------------------------------------------------
# Parameter transactions (SET_PARAM, command 0x08)
# ---------------------------------------------------------------------------
class ParamOpcode(IntEnum):
    """Operation selector carried in byte1 of a SET_PARAM frame.

    ==========  ==========================================  ==============
    Value       Meaning                                     DLC
    ==========  ==========================================  ==============
    0x00        GET_ACTIVE - read the active image           >= 4
    0x01        GET_STAGE  - read the staged image           >= 4
    0x02        WRITE      - stage a new value                8
    0x03        COMMIT     - validate and publish            any, id = 0
    0x04        SAVE       - persist to flash                 any, id = 0
    ==========  ==========================================  ==============

    ``COMMIT`` and ``SAVE`` require the parameter ID field to be 0, and ``SAVE``
    additionally requires IDLE with no pending commit.
    """
    GET_ACTIVE  = 0x00
    GET_STAGE   = 0x01
    WRITE       = 0x02
    COMMIT      = 0x03
    SAVE        = 0x04

    # Descriptive aliases for the same wire values.
    READ_ACTIVE     = 0x00
    READ_STAGED     = 0x01
    SUBMIT          = 0x03
    PERSIST         = 0x04


class ParamRespOpcode(IntEnum):
    """Opcode echoed back in byte0 of a parameter response: ``request | 0x80``."""
    GET_ACTIVE  = 0x80
    GET_STAGE   = 0x81
    WRITE       = 0x82
    COMMIT      = 0x83
    SAVE        = 0x84


class ParamErrorCode(IntEnum):
    """Result code carried in byte1 of a parameter response frame."""
    OK          = 0x00
    ARG         = 0x01
    UNKNOWN_ID  = 0x02
    ACCESS      = 0x03
    TYPE        = 0x04
    RANGE       = 0x05
    VALIDATE    = 0x06
    NOT_INIT    = 0x07
    NOT_IDLE    = 0x08
    PENDING     = 0x09
    FLASH       = 0x0A
    APPLY       = 0x0B
    STATE       = 0x0C

    # Descriptive aliases for the same wire values.
    SUCCESS                 = 0x00
    INVALID_ARGUMENT        = 0x01
    UNKNOWN_PARAM_ID        = 0x02
    READ_ONLY               = 0x03
    NO_PERMISSION           = 0x03
    TYPE_UNAVAILABLE        = 0x04
    VALUE_OUT_OF_RANGE      = 0x05
    GROUP_CHECK_FAILED      = 0x06
    PARAM_NOT_INITIALIZED   = 0x07
    PENDING_UNCOMMITTED     = 0x09
    FLASH_SAVE_FAILED       = 0x0A
    APPLY_READBACK_MISMATCH = 0x0B


class ParamType(IntEnum):
    """Wire encoding of a parameter value: IEEE-754 f32 or little-endian u32."""
    F32 = 0
    U32 = 1


class ParamAccess(IntEnum):
    """Whether a parameter can be written through the CAN interface."""
    READ_WRITE  = 0
    READ_ONLY   = 1


class ParamId(IntEnum):
    """Parameter identifiers carried in bytes 2..3 (little endian, u16).

    Values follow ``CAN帧全解.md`` §3.1. ``0x010F`` is not assigned by the
    documented firmware and is left out on purpose.
    """
    NONE = 0x0000

    NODE_ID                 = 0x0100
    POS_ERROR_LIMIT         = 0x0101
    SOFT_LIMIT_MIN          = 0x0102
    SOFT_LIMIT_MAX          = 0x0103
    FF_VEL_GAIN             = 0x0104
    FF_INERTIA              = 0x0105
    FF_VISCOSITY            = 0x0106
    KP_POS                  = 0x0107
    KI_POS                  = 0x0108
    KD_POS                  = 0x0109
    POS_ERR_TIMEOUT_MS      = 0x010A
    SOFT_LIMIT_TIMEOUT_MS   = 0x010B
    FOC_SPEED_RAMP_RATE     = 0x010C
    IA_GAIN                 = 0x010D
    IB_GAIN                 = 0x010E
    # 0x010F is unassigned in the documented firmware.
    VBUS_GAIN               = 0x0110
    NTC_R25_CAL             = 0x0111
    ENCODER_OFFSET          = 0x0112
    ENCODER_DIRECTION       = 0x0113


@dataclass(frozen=True, slots=True)
class ParamSpec:
    """Static description of one parameter: type, range, and CAN access."""
    param_id: int
    name: str
    type: ParamType
    minimum: float
    maximum: float
    access: ParamAccess
    unit: str = ""


#: Single source of truth for the parameter table, keyed by ``ParamId`` value.
PARAM_SPECS: dict[int, ParamSpec] = {
    spec.param_id: spec
    for spec in (
        ParamSpec(ParamId.NODE_ID, "node_id", ParamType.U32, 1, 12,
                  ParamAccess.READ_ONLY, "1"),
        ParamSpec(ParamId.POS_ERROR_LIMIT, "pos_error_limit", ParamType.F32,
                  0.0001, 6.28319, ParamAccess.READ_WRITE, "rad"),
        ParamSpec(ParamId.SOFT_LIMIT_MIN, "soft_limit_min", ParamType.F32,
                  -3.141593, 3.141593, ParamAccess.READ_WRITE, "rad"),
        ParamSpec(ParamId.SOFT_LIMIT_MAX, "soft_limit_max", ParamType.F32,
                  -3.141593, 3.141593, ParamAccess.READ_WRITE, "rad"),
        ParamSpec(ParamId.FF_VEL_GAIN, "ff_vel_gain", ParamType.F32,
                  0, 2, ParamAccess.READ_WRITE),
        ParamSpec(ParamId.FF_INERTIA, "ff_inertia", ParamType.F32,
                  0, 100, ParamAccess.READ_WRITE, "kg*m^2"),
        ParamSpec(ParamId.FF_VISCOSITY, "ff_viscosity", ParamType.F32,
                  0, 100, ParamAccess.READ_WRITE, "Nm*s/rad"),
        ParamSpec(ParamId.KP_POS, "kp_pos", ParamType.F32,
                  0, 1000, ParamAccess.READ_WRITE),
        ParamSpec(ParamId.KI_POS, "ki_pos", ParamType.F32,
                  0, 10000, ParamAccess.READ_WRITE),
        ParamSpec(ParamId.KD_POS, "kd_pos", ParamType.F32,
                  0, 1000, ParamAccess.READ_WRITE),
        ParamSpec(ParamId.POS_ERR_TIMEOUT_MS, "pos_err_timeout_ms", ParamType.U32,
                  1, 60000, ParamAccess.READ_WRITE, "ms"),
        ParamSpec(ParamId.SOFT_LIMIT_TIMEOUT_MS, "soft_limit_timeout_ms",
                  ParamType.U32, 1, 60000, ParamAccess.READ_WRITE, "ms"),
        ParamSpec(ParamId.FOC_SPEED_RAMP_RATE, "foc_speed_ramp_rate", ParamType.F32,
                  0.001, 10000, ParamAccess.READ_WRITE, "rad/s^2"),
        ParamSpec(ParamId.IA_GAIN, "ia_gain", ParamType.F32,
                  0.5, 1.5, ParamAccess.READ_ONLY),
        ParamSpec(ParamId.IB_GAIN, "ib_gain", ParamType.F32,
                  0.5, 1.5, ParamAccess.READ_ONLY),
        ParamSpec(ParamId.VBUS_GAIN, "vbus_gain", ParamType.F32,
                  0.5, 1.5, ParamAccess.READ_ONLY),
        ParamSpec(ParamId.NTC_R25_CAL, "ntc_r25_cal", ParamType.F32,
                  1000, 100000, ParamAccess.READ_ONLY, "ohm"),
        ParamSpec(ParamId.ENCODER_OFFSET, "encoder_offset", ParamType.F32,
                  0, 6.28319, ParamAccess.READ_ONLY, "rad"),
        ParamSpec(ParamId.ENCODER_DIRECTION, "encoder_direction", ParamType.F32,
                  -1.0, 1.0, ParamAccess.READ_ONLY),
    )
}


def param_spec(param_id: int) -> ParamSpec | None:
    """Return the :class:`ParamSpec` of a parameter, or ``None`` if unknown."""
    try:
        return PARAM_SPECS.get(int(param_id))
    except (TypeError, ValueError):
        return None


class FaultGroupBitmap(IntFlag):
    """Grouped failure bitmap returned as the value of a failed COMMIT.

    Bit 0 is unused. The exact grouping is firmware internal and only the
    ``POS`` bit (``0x10``) is exercised by the documented example.
    """
    NONE                = 0
    SPEED               = 1 << 1
    ID                  = 1 << 2
    IQ                  = 1 << 3
    POS                 = 1 << 4
    FEEDFORWARD         = 1 << 5
    VELOCITY_RAMP       = 1 << 6
    NODE_ID             = 1 << 7
    ALIGNMENT           = 1 << 8
    POSITION_FOLLOW     = 1 << 9
    SOFT_LIMIT          = 1 << 10
    COMM_LOSS           = 1 << 11
    ZERO_OFFSET         = 1 << 12
    CALIBRATION         = 1 << 13
    VF_ENCODER_FILTER   = 1 << 14


# ---------------------------------------------------------------------------
# Fault reporting (slow status byte4 and fault event frames)
# ---------------------------------------------------------------------------
class FaultCode(IntEnum):
    """Primary fault code, shared by the slow status and the fault event frame."""
    NONE            = 0
    HARDWARE        = 1
    STALL           = 2
    ENCODER_STALL   = 3
    OVERTEMP        = 4
    OVERVOLT        = 5
    UNDERVOLT       = 6
    OVERSPEED       = 7
    PHASE_OC        = 8
    I2T             = 9
    POS_ERROR       = 10
    SOFT_LIMIT      = 11
    COMM_TIMEOUT    = 12
    TARGET_TIMEOUT  = 13


class FaultMask(IntFlag):
    """``fault_mask`` bits: bit n corresponds to fault code n."""
    NONE            = 0
    HARDWARE        = 1 << FaultCode.HARDWARE
    STALL           = 1 << FaultCode.STALL
    ENCODER_STALL   = 1 << FaultCode.ENCODER_STALL
    OVERTEMP        = 1 << FaultCode.OVERTEMP
    OVERVOLT        = 1 << FaultCode.OVERVOLT
    UNDERVOLT       = 1 << FaultCode.UNDERVOLT
    OVERSPEED       = 1 << FaultCode.OVERSPEED
    PHASE_OC        = 1 << FaultCode.PHASE_OC
    I2T             = 1 << FaultCode.I2T
    POS_ERROR       = 1 << FaultCode.POS_ERROR
    SOFT_LIMIT      = 1 << FaultCode.SOFT_LIMIT
    COMM_TIMEOUT    = 1 << FaultCode.COMM_TIMEOUT
    TARGET_TIMEOUT  = 1 << FaultCode.TARGET_TIMEOUT


class FaultFlag(IntFlag):
    """Flag bits of byte1 in a fault event frame (0x300 + node)."""
    NONE                = 0
    NOT_READY           = 0x01
    DRIVER_STATUS_VALID = 0x02


class SlowFlag(IntFlag):
    """Flag bits of byte7 in a slow status frame (0x280 + node)."""
    NONE            = 0
    RECOVER_READY   = 0x01
    POSITION_VALID  = 0x02
    DERATING        = 0x04
    RESERVED_3      = 0x08
    RESERVED_4      = 0x10
    RESERVED_5      = 0x20
    RESERVED_6      = 0x40
    RESERVED_7      = 0x80


#: Bits 4..5 of the slow status flags carry the safety action actually applied
#: (0 DAMP / 1 COAST / 2 BRAKE), see :class:`EstoAction`.
SLOW_FLAG_ACTION_MASK: int = 0x30
SLOW_FLAG_ACTION_SHIFT: int = 4


# ---------------------------------------------------------------------------
# Boot diagnostics (GET_BOOT_DIAG reply, 0x500 + node)
# ---------------------------------------------------------------------------
class BootDiagCode(IntEnum):
    """Boot diagnostic code carried in byte0 of a boot diagnostic frame."""
    OK                  = 0
    PARAM_APPLY         = 1
    TIM1_START          = 2
    ADC1_CALIBRATION    = 3
    ADC2_CALIBRATION    = 4
    SENSE_INIT          = 5
    UNDERVOLTAGE        = 6
    DRV_SELF_CHECK      = 7


class BootloaderRejectReason(IntEnum):
    """Why ENTER_BOOTLOADER was refused (byte1 of 0x580 + node)."""
    STATE_NOT_ALLOWED   = 1
    BACKUP_REGISTER     = 2


# ---------------------------------------------------------------------------
# DRV8353 status registers (fault event frame byte4..7)
# ---------------------------------------------------------------------------
class MotorFaultCode_ff(IntFlag):
    """DRV8353 fault status register 1 (``STATUS1``)."""
    NONE     = 0
    VDS_LC   = 0x0001
    VDS_HC   = 0x0002
    VDS_LB   = 0x0004
    VDS_HB   = 0x0008
    VDS_LA   = 0x0010
    VDS_HA   = 0x0020
    OTSD     = 0x0040
    UVLO     = 0x0080
    GDF      = 0x0100
    VDS_OCP  = 0x0200
    FAULT    = 0x0400


class MotorFaultCode_ss(IntFlag):
    """DRV8353 fault status register 2 (``STATUS2``)."""
    NONE     = 0
    VGS_LC   = 0x0001
    VGS_HC   = 0x0002
    VGS_LB   = 0x0004
    VGS_HB   = 0x0008
    VGS_LA   = 0x0010
    VGS_HA   = 0x0020
    GDUV     = 0x0040
    OTW      = 0x0080
    SC_OC    = 0x0100
    SB_OC    = 0x0200
    SA_OC    = 0x0400


# Legacy names from the pre-0.4 protocol. The wire encoding is unchanged.
MotorFaultCode_z = FaultCode
MotorFaultCode_mask = FaultMask
