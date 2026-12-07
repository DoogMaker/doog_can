"""Define constants and enumerations for the CAN motor protocol.

This module is the single source of truth for the wire protocol and mirrors the
Rust implementation in ``reference_examples/flow_driver``
(``src/protocol/constants.rs``). Keep the numeric values in sync with it.
"""
from enum import IntEnum
from enum import IntFlag

# ---------------------------------------------------------------------------
# Frame arbitration IDs
# ---------------------------------------------------------------------------
# Base arbitration ID for outgoing command frames.
CMD_FRAME_ID_BASE: int = 0x100
# Base arbitration ID for incoming status feedback frames.
FEEDBACK_FRAME_ID_BASE: int = 0x200
# Base arbitration ID for incoming fault detail frames.
FEEDBACK_FAULT_ID_BASE: int = 0x300
# Base arbitration ID for incoming parameter response frames.
FEEDBACK_PARAM_ID_BASE: int = 0x400

# Minimum valid motor node ID.
NODE_ID_MIN: int = 1
# Maximum valid motor node ID.
NODE_ID_MAX: int = 12
# Length in bytes of every CAN data field.
CAN_DATA_LEN: int = 8

# CAN bus bitrate in bits per second.
CAN_BITRATE_BPS: int = 1_000_000

# Communication timeout in milliseconds.
COMM_TIMEOUT_MS: float = 20.0

# ---------------------------------------------------------------------------
# Keep-alive timing, mirroring ALIVE_TIMEOUT / SEND_TIMEOUT / INIT_ITER in the
# Rust reference implementation (``src/can/constants.rs``).
# ---------------------------------------------------------------------------
# Heartbeat interval of every single node, independent of how many nodes are
# kept alive.
ALIVE_TIMEOUT_MS: int = 15
# Tick of the keep-alive scheduling loop.
KEEPALIVE_TICK_MS: int = 2
# Initial start offset per node id, so nodes do not all fire in the same tick.
KEEPALIVE_INIT_STAGGER_MS: int = 1

# ---------------------------------------------------------------------------
# Scale factors used to convert between physical values and raw integers.
# ---------------------------------------------------------------------------
SCALE_SPEED: int        = 10
SCALE_VOLTAGE: int      = 100
SCALE_TORQUE: int       = 100
SCALE_POSITION: int     = 10_000
SCALE_CURRENT: int      = 100
SCALE_BUS_VOLTAGE: int  = 10


class CmdList(IntEnum):
    """Command identifiers sent from the host to a motor node.

    Values follow ``EncodeCommand`` in the Rust reference implementation:

    0x01  TARGET_SPEED        Set target speed (rad/s).
    0x02  OPENLOOP_VOLTAGE    Set open-loop voltage (V).
    0x03  SWITCH_MODELS       Switch control mode.
    0x04  SET_DIRECTION       Set rotation direction.
    0x05  TARGET_TORQUE       Set target torque (N*m).
    0x06  TARGET_STATE        Set target position (rad).
    0x07  KEEPALIVE           Keep-alive heartbeat with no payload.
    0x08  ASKSTATUS           Request a status feedback frame.
    0x09  SET_NODE_NUMBER     Reassign the node ID of the motor.
    0x0A  GENERAL_PARAMETERS  Read/write/submit/save/reset parameters.

    The legacy member names (``SPEED``, ``VOLTAGE``, ``MODE``, ``DIRECTION``,
    ``TORQUE``, ``POSITION``) are kept as aliases so existing call sites keep
    working.
    """
    TARGET_SPEED        = 0x01
    OPENLOOP_VOLTAGE    = 0x02
    SWITCH_MODELS       = 0x03
    SET_DIRECTION       = 0x04
    TARGET_TORQUE       = 0x05
    TARGET_STATE        = 0x06
    KEEPALIVE           = 0x07
    ASKSTATUS           = 0x08
    SET_NODE_NUMBER     = 0x09
    GENERAL_PARAMETERS  = 0x0A

    # Legacy aliases (same values as the members above).
    SPEED       = 0x01
    VOLTAGE     = 0x02
    MODE        = 0x03
    DIRECTION   = 0x04
    TORQUE      = 0x05
    POSITION    = 0x06


class SwitchMode(IntEnum):
    """
    0	IDLE	                No output.
    1	open-loop	            Open-loop voltage/speed drive.
    2	align	                Two-step rotor alignment.
    3	closed-loop torque      With Iq directly commanded.
    4   closed-loop speed	    Speed loop -> current loop.
    5	closed-loop position	Position loop -> speed loop -> current loop.
    6   FAULT                   Fault state (feedback only).
    """
    IDLE            = 0
    OPENLOOP        = 1
    ALIGN           = 2
    CLOSED_TORQUE   = 3
    CLOSED_SPEED    = 4
    CLOSED_POSITION = 5
    FAULT           = 6


# The same 0..6 value set is used for the command side and the feedback side.
CommandMode = SwitchMode
FeedbackMode = SwitchMode


class Direction(IntEnum):
    """
    0  Forward rotation
    1  Reverse rotation
    """
    FORWARD = 0
    REVERSE = 1


class SystemStatus(IntEnum):
    """
    0  idle/ready(IDLE)
    1  in alignment/open-loop/closed-loop is True
    2  FAULT
    """
    IDLE    = 0
    RUNNING = 1
    FAULT   = 2


# ---------------------------------------------------------------------------
# Parameter access (GeneralParameters command, 0x0A)
# ---------------------------------------------------------------------------
class ParamOpcode(IntEnum):
    """Operation selector sent in byte1 of a GENERAL_PARAMETERS frame.

    0x00  READ_EFFECTIVE      Read the effective (stored) value.
    0x01  READ_TEMPORARY      Read the staged (temporary) value.
    0x02  WRITE_TEMPORARY     Write a staged value.
    0x03  SUBMIT              Apply staged values.
    0x04  SAVE                Persist effective values to flash.
    0x05  RESET_DEFAULT       Restore factory defaults.
    """
    READ_EFFECTIVE  = 0x00
    READ_TEMPORARY  = 0x01
    WRITE_TEMPORARY = 0x02
    SUBMIT          = 0x03
    SAVE            = 0x04
    RESET_DEFAULT   = 0x05


class ParamRespOpcode(IntEnum):
    """Opcode echoed back in byte0 of a parameter response frame.

    The firmware echoes ``request_opcode | 0x80``, so the values map one to one
    onto :class:`ParamOpcode` (0x00 -> 0x80 ... 0x05 -> 0x85).

    Note:
        The Rust reference names 0x84 as ``SubmitEffectiveval`` and 0x85 as
        ``SaveEffectiveval``, which is one slot off from the values its own
        tests feed in. The test data (``0x83`` logged as commit, ``0x84`` as
        save, ``0x85`` as reset, plus the ``0x83`` + ``APPLYREADBACKMISMATCH``
        + ``0x00000002`` grouped-bitmap case) shows the firmware semantics, and
        this enumeration follows the firmware.
    """
    READ_EFFECTIVE  = 0x80
    READ_TEMPORARY  = 0x81
    WRITE_TEMPORARY = 0x82
    SUBMIT          = 0x83
    SAVE            = 0x84
    RESET_DEFAULT   = 0x85


class ParamErrorCode(IntEnum):
    """Result code reported in byte1 of a parameter response frame.

    0x00  SUCCESS
    0x01  INVALID_PARAM
    0x02  UNKNOWN_PARAM_ID
    0x03  NO_PERMISSION
    0x04  TYPE_UNAVAILABLE
    0x05  VALUE_OUT_OF_RANGE
    0x06  GROUP_CHECK_FAILED
    0x07  PARAM_NOT_INITIALIZED
    0x08  NOT_IDLE
    0x09  PENDING_UNCOMMITTED
    0x0A  FLASH_SAVE_FAILED
    0x0B  APPLY_READBACK_MISMATCH
    """
    SUCCESS                 = 0x00
    INVALID_PARAM           = 0x01
    UNKNOWN_PARAM_ID        = 0x02
    NO_PERMISSION           = 0x03
    TYPE_UNAVAILABLE        = 0x04
    VALUE_OUT_OF_RANGE      = 0x05
    GROUP_CHECK_FAILED      = 0x06
    PARAM_NOT_INITIALIZED   = 0x07
    NOT_IDLE                = 0x08
    PENDING_UNCOMMITTED     = 0x09
    FLASH_SAVE_FAILED       = 0x0A
    APPLY_READBACK_MISMATCH = 0x0B


class ParamId(IntEnum):
    """Parameter identifiers carried in bytes 2..4 (little endian, u16).

    Values mirror ``GeneralParametersByte23`` in the Rust reference.
    """
    NONE = 0x0000

    # 0x01 group: control loops and motor configuration.
    SPEED_LOOP_KP       = 0x0100
    SPEED_LOOP_KI       = 0x0101
    SPEED_LOOP_KD       = 0x0102
    ID_LOOP_KP          = 0x0103
    ID_LOOP_KI          = 0x0104
    ID_LOOP_KD          = 0x0105
    IP_LOOP_KP_LIMIT    = 0x0106
    IP_LOOP_KI_LIMIT    = 0x0107
    IP_LOOP_KD_LIMIT    = 0x0108
    POS_LOOP_KP         = 0x0109
    POS_LOOP_KI         = 0x010A
    POS_LOOP_KD         = 0x010B
    FEEDFORWARD_VEL_GAIN    = 0x010C
    FEEDFORWARD_INERTIA     = 0x010D
    FEEDFORWARD_VISCOSITY   = 0x010E
    FEEDFORWARD_POS_TC      = 0x010F
    FEEDFORWARD_ACC_TC      = 0x0110
    NODE_ID                 = 0x0111
    ALIGNMENT_VOLTAGE       = 0x0112
    SINGLE_STEP_DELAY       = 0x0113
    AVERAGING_WINDOWS       = 0x0114
    POSITION_ERROR_TIMEOUT_TICK = 0x0115
    SOFT_LIMIT_TIMEOUT_TICK     = 0x0116
    POSITION_ERROR_THRESHOLD    = 0x0117
    SOFT_LIMIT_LOWER            = 0x0118
    SOFT_LIMIT_UPPER            = 0x0119
    CONNECTIONLOSS_RUNNING      = 0x011A
    CONNECTIONLOSS_STANDBY      = 0x011B
    CONTROL_AUTHORITY_WINDOW    = 0x011C
    VELOCITY_RAMP               = 0x011D
    VF_GAIN                     = 0x011E
    VOLTAGE_COMPENSATION        = 0x011F
    ENCODER_ANGLE               = 0x0120
    ENCODER_VELOCITY_FILTER_COEFF   = 0x0121
    OUTPUT_ANGLE                    = 0x0122
    OUTPUT_VELOCITY_FILTER_COEFF    = 0x0123

    # 0x02 group: status and diagnostics (read only).
    PAGE_INVALID_MASK_A      = 0x0200
    PAGE_INVALID_MASK_B      = 0x0201
    LOAD_OK                  = 0x0202
    CONFIGURED               = 0x0203
    SAVE_OK                  = 0x0204
    APPLY_MISMATCH_COUNT     = 0x0205
    APPLY_FAIL_MASK          = 0x0206
    STAGE_PENDING            = 0x0207
    DIRTY_FIELD_COUNT        = 0x0208
    ACTIVE_NODE_ID           = 0x0209
    DRIVE_MODE               = 0x020A
    SAVE_ALLOWED             = 0x020B
    IMAGE_VERSION            = 0x020C
    WRITE_COUNTER            = 0x020D
    LAST_APPLY_RESULT        = 0x020E
    INITIALIZED              = 0x020F
    MOTOR_READY              = 0x0210
    CALIBRATION_SAVE_PENDING = 0x0211
    DIRTY_GROUP_MASK         = 0x0212
    CAN_FILTER_APPLIED       = 0x0213
    DIAGNOSTICS_VERSION      = 0x0214

    # 0x03 group: calibration data.
    IA_GAIN             = 0x0300
    IB_GAIN             = 0x0301
    VBUS_GAIN           = 0x0302
    NTC_R25_CAL         = 0x0303
    KT_MEASURED         = 0x0304
    ZERO_OFFSET         = 0x0305
    PROFILE_ID          = 0x0306
    POWER_CLASS         = 0x0307
    ENCODER_OFFSET      = 0x0308
    ENCODER_DIRECTION   = 0x0309


class FaultGroupBitmap(IntFlag):
    """Grouped dirty/apply bitmap returned when a SUBMIT readback mismatches.

    Mirrors ``GroupedBitmap2`` in the Rust reference. Bit 0 is unused.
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
# Fault detail frame enumerations (0x300 + node_id)
# ---------------------------------------------------------------------------
class MotorFaultCode_z(IntEnum):
    """
    0   NONE
    1   HARDWARE
    2   STALL
    3   ENCODER_STALL
    4   OVERTEMP
    5   OVERVOLT
    6   UNDERVOLT
    7   OVERSPEED
    8   PHASE_OC
    9   I2T
    10  POS_ERROR
    11  SOFT_LIMIT
    12  COMM_TIMEOUT
    """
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


class MotorFaultCode_mask(IntFlag):
    """
    1   HARDWARE
    2   STALL
    3   ENCODER_STALL
    4   OVERTEMP
    5   OVERVOLT
    6   UNDERVOLT
    7   OVERSPEED
    8   PHASE_OC
    9   I2T
    10  POS_ERROR
    11  SOFT_LIMIT
    12  COMM_TIMEOUT
    """
    HARDWARE        = 0x0002
    STALL           = 0x0004
    ENCODER_STALL   = 0x0008
    OVERTEMP        = 0x0010
    OVERVOLT        = 0x0020
    UNDERVOLT       = 0x0040
    OVERSPEED       = 0x0080
    PHASE_OC        = 0x0100
    I2T             = 0x0200
    POS_ERROR       = 0x0400
    SOFT_LIMIT      = 0x0800
    COMM_TIMEOUT    = 0x1000


class MotorFaultCode_ff(IntFlag):
    """
    0 	0x0001 	VDS_LC 	C-phase low-side VDS overcurrent
    1 	0x0002 	VDS_HC 	C-phase high-side VDS overcurrent
    2 	0x0004 	VDS_LB 	B-phase low-side VDS overcurrent
    3 	0x0008 	VDS_HB 	B-phase high-side VDS overcurrent
    4 	0x0010 	VDS_LA 	A-phase low-side VDS overcurrent
    5 	0x0020 	VDS_HA 	A-phase high-side VDS overcurrent
    6 	0x0040 	OTSD 	Overtemperature shutdown (junction temp exceeded; check heatsink / sustained high current)
    7 	0x0080 	UVLO 	Undervoltage lockout (VM supply too low; check bus / supply dip)
    8 	0x0100 	GDF 	Gate-driver fault (driver-stage general fault)
    9 	0x0200 	VDS_OCP 	VDS monitor overcurrent (phase current exceeds VDS_LVL threshold; usually stall / short circuit)
    10 	0x0400 	FAULT 	Fault status bit (nFAULT logic OR): latches high on any hardware fault; use as a master switch, not as an individual fault cause
    """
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
    """
    0 	0x0001 	VGS_LC 	C-phase low-side MOSFET VGS gate drive fault
    1 	0x0002 	VGS_HC 	C-phase high-side MOSFET VGS gate drive fault
    2 	0x0004 	VGS_LB 	B-phase low-side MOSFET VGS gate drive fault
    3 	0x0008 	VGS_HB 	B-phase high-side MOSFET VGS gate drive fault
    4 	0x0010 	VGS_LA 	A-phase low-side MOSFET VGS gate drive fault
    5 	0x0020 	VGS_HA 	A-phase high-side MOSFET VGS gate drive fault
    6 	0x0040 	GDUV 	Gate-driver undervoltage (VCP / VGLS, charge pump abnormal)
    7 	0x0080 	OTW 	Overtemperature warning (no shutdown; precedes OTSD, can be used as early warning)
    8 	0x0100 	SC_OC 	C-phase current sense amplifier (CSA) overcurrent
    9 	0x0200 	SB_OC 	B-phase CSA overcurrent
    10 	0x0400 	SA_OC 	A-phase CSA overcurrent
    """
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
