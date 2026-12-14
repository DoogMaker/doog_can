"""Byte level assertions for every example row in ``CAN帧全解.md``.

The document is the wire specification, so this module is deliberately dumb: it
reproduces the example frames exactly as printed (node = 1, DLC and payload) and
compares them with what the library builds or decodes. If one of these tests
fails, either the library or the document is wrong and both must be reconciled
before talking to real hardware.
"""
import pytest

import doog_can as dc


def frame(text: str) -> bytes:
    """Parse a hex string like ``"01 02"`` into bytes."""
    return bytes.fromhex(" ".join(text.split()))


# ---------------------------------------------------------------------------
# §1.1 Motion control (0x100 + node, node = 1)
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    ("builder", "expected_id", "expected"),
    [
        (lambda: dc.build_set_mode_frame(1, dc.Mode.IDLE), 0x101, "01 00"),
        (lambda: dc.build_set_mode_frame(1, dc.Mode.SPEED), 0x101, "01 01"),
        (lambda: dc.build_set_mode_frame(1, dc.Mode.POSITION), 0x101, "01 02"),
        (lambda: dc.build_set_mode_frame(1, dc.Mode.MIT), 0x101, "01 03"),
        (lambda: dc.build_set_speed_frame(1, 10.0), 0x101, "02 64 00"),
        (lambda: dc.build_set_speed_frame(1, -5.0), 0x101, "02 CE FF"),
        (lambda: dc.build_set_speed_frame(1, 0.0), 0x101, "02 00 00"),
        (lambda: dc.build_set_position_frame(1, 0.0), 0x101, "03 00 00 00 00"),
        (lambda: dc.build_set_position_frame(1, 1.5), 0x101, "03 98 3A 00 00"),
        (lambda: dc.build_set_position_frame(1, -1.5), 0x101, "03 68 C5 FF FF"),
        (lambda: dc.build_set_position_frame(1, 3.0), 0x101, "03 30 75 00 00"),
    ],
)
def test_motion_rows(builder, expected_id, expected):
    """§1.1: mode, speed and position frames."""
    frame_id, data = builder()
    assert frame_id == expected_id
    assert data == frame(expected)


# ---------------------------------------------------------------------------
# §1.2 E-stop / fault / node id
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    ("builder", "expected"),
    [
        (lambda: dc.build_set_estop_frame(1, dc.EstoAction.DAMP), "04 00"),
        (lambda: dc.build_set_estop_frame(1, dc.EstoAction.COAST), "04 01"),
        (lambda: dc.build_set_estop_frame(1, dc.EstoAction.BRAKE), "04 02"),
        (lambda: dc.build_clear_fault_frame(1), "06"),
        (lambda: dc.build_set_node_id_frame(1, 5), "05 05"),
        (lambda: dc.build_set_node_id_frame(1, 12), "05 0C"),
    ],
)
def test_estop_rows(builder, expected):
    """§1.2: emergency stop, fault clearing and node renumbering."""
    frame_id, data = builder()
    assert frame_id == 0x101
    assert data == frame(expected)


# ---------------------------------------------------------------------------
# §1.3 Queries and bootloader entry
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    ("builder", "expected"),
    [
        (lambda: dc.build_get_status_frame(1), "07"),
        (lambda: dc.build_get_info_frame(1), "09"),
        (lambda: dc.build_get_boot_diag_frame(1), "0A"),
        (lambda: dc.build_enter_bootloader_frame(1), "0B 46 4C 55 50"),
    ],
)
def test_query_rows(builder, expected):
    """§1.3: GET_STATUS, GET_INFO, GET_BOOT_DIAG and ENTER_BOOTLOADER."""
    frame_id, data = builder()
    assert frame_id == 0x101
    assert data == frame(expected)


def test_broadcast_row():
    """§1.3: the reserved broadcast frame is ignored by the node."""
    frame_id, data = dc.build_broadcast_frame()
    assert frame_id == 0x080
    assert data == frame("00 00 00 00 00 00 00 00")


# ---------------------------------------------------------------------------
# §2 MIT data frames (0x110 + node)
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    ("args", "expected"),
    [
        ((0.0, 0.0, 0.0, 0.0, 0.0), "00 00 00 00 00 00 00 00"),
        ((12.5, 0.0, 0.64, 0.128, 0.0), "10 27 00 00 28 00 05 00"),
        ((-12.5, -10.0, 0.64, 0.128, -1.2), "F0 D8 9C 0F 28 00 05 B5"),
    ],
)
def test_mit_rows(args, expected):
    """§2: q/v/kp/kd/tau packed little endian into one uint64."""
    frame_id, data = dc.build_mit_frame(1, *args)
    assert frame_id == 0x111
    assert data == frame(expected)


@pytest.mark.parametrize(
    ("data", "expected"),
    [
        ("00 00 00 00 00 00 00 00", (0.0, 0.0, 0.0, 0.0, 0.0)),
        ("10 27 00 00 28 00 05 00", (12.5, 0.0, 0.64, 0.128, 0.0)),
        ("F0 D8 9C 0F 28 00 05 B5", (-12.5, -10.0, 0.64, 0.128, -1.2)),
    ],
)
def test_mit_rows_decode(data, expected):
    """§2: the documented MIT payloads decode back to their fields."""
    mit = dc.decode_mit(frame(data))
    assert (mit.q, mit.v, mit.kp, mit.kd, mit.tau) == pytest.approx(expected, abs=1e-9)


# ---------------------------------------------------------------------------
# §3.2 Parameter requests
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    ("builder", "expected"),
    [
        (lambda: dc.build_param_frame(1, dc.ParamOpcode.GET_ACTIVE, dc.ParamId.POS_ERROR_LIMIT), "08 00 01 01"),
        (lambda: dc.build_param_frame(1, dc.ParamOpcode.GET_STAGE, dc.ParamId.KP_POS), "08 01 07 01"),
        (lambda: dc.build_param_frame(1, dc.ParamOpcode.WRITE, dc.ParamId.KP_POS, 20.0), "08 02 07 01 00 00 A0 41"),
        (lambda: dc.build_param_frame(1, dc.ParamOpcode.WRITE, dc.ParamId.FOC_SPEED_RAMP_RATE, 80.0), "08 02 0C 01 00 00 A0 42"),
        (lambda: dc.build_param_frame(1, dc.ParamOpcode.WRITE, dc.ParamId.POS_ERROR_LIMIT, 0.05), "08 02 01 01 CD CC 4C 3D"),
        (lambda: dc.build_param_frame(1, dc.ParamOpcode.WRITE, dc.ParamId.NODE_ID, 5), "08 02 00 01 05 00 00 00"),
        (lambda: dc.build_param_frame(1, dc.ParamOpcode.WRITE, dc.ParamId.POS_ERROR_LIMIT, 7.0), "08 02 01 01 00 00 E0 40"),
        (lambda: dc.build_param_frame(1, dc.ParamOpcode.COMMIT), "08 03 00 00"),
        (lambda: dc.build_param_frame(1, dc.ParamOpcode.SAVE), "08 04 00 00"),
    ],
)
def test_parameter_request_rows(builder, expected):
    """§3.2: read, write, commit and save requests."""
    frame_id, data = builder()
    assert frame_id == 0x101
    assert data == frame(expected)


# ---------------------------------------------------------------------------
# §4 Fast status (0x200 + node)
# ---------------------------------------------------------------------------
def test_fast_status_ready_idle():
    """§4: READY + IDLE with zero position/velocity/torque."""
    report = dc.decode_fast_status(frame("00 00 00 00 00 00 00 00"))
    assert report.safety is dc.SafetyState.READY
    assert report.mode is dc.Mode.IDLE
    assert (report.position, report.velocity, report.torque) == (0.0, 0.0, 0.0)


def test_fast_status_position_row():
    """§4: READY + POSITION, 1.000 rad, 0.50 rad/s, 1.25 Nm."""
    report = dc.decode_fast_status(frame("00 02 E8 03 32 00 7D 00"))
    assert report.safety is dc.SafetyState.READY
    assert report.mode is dc.Mode.POSITION
    assert report.position == pytest.approx(1.0)
    assert report.velocity == pytest.approx(0.5)
    assert report.torque == pytest.approx(1.25)


def test_fast_status_damping_row():
    """§4: DAMPING + SPEED with zero feedback."""
    report = dc.decode_fast_status(frame("01 01 00 00 00 00 00 00"))
    assert report.safety is dc.SafetyState.DAMPING
    assert report.mode is dc.Mode.SPEED


# ---------------------------------------------------------------------------
# §5 Slow status (0x280 + node)
# ---------------------------------------------------------------------------
def test_slow_status_healthy_row():
    """§5: 24.00 V, 45.3 degC, no fault, recover_ready + feedback valid."""
    report = dc.decode_slow_status(frame("60 09 C5 01 00 00 00 03"))
    assert report.bus_voltage == pytest.approx(24.0)
    assert report.temperature == pytest.approx(45.3)
    assert report.fault_code is dc.FaultCode.NONE
    assert report.fault_mask == dc.FaultMask.NONE
    assert report.recover_ready is True
    assert report.position_valid is True
    assert report.derating is False
    assert report.safety_action is dc.EstoAction.DAMP


def test_slow_status_fault_row():
    """§5: 23.50 V, 52.0 degC, OVERTEMP, mask bit4, derating, DAMP action."""
    report = dc.decode_slow_status(frame("2E 09 08 02 04 10 00 07"))
    assert report.bus_voltage == pytest.approx(23.5)
    assert report.temperature == pytest.approx(52.0)
    assert report.fault_code is dc.FaultCode.OVERTEMP
    assert report.fault_mask == dc.FaultMask.OVERTEMP
    assert report.recover_ready is True
    assert report.position_valid is True
    assert report.derating is True
    assert report.safety_action is dc.EstoAction.DAMP


# ---------------------------------------------------------------------------
# §6 Fault event (0x300 + node)
# ---------------------------------------------------------------------------
def test_fault_hardware_row():
    """§6: HARDWARE(1), not READY, mask bit1, STATUS1 = 0x0040."""
    report = dc.decode_fault(frame("01 03 02 00 40 00 00 00"))
    assert report.fault_code is dc.FaultCode.HARDWARE
    assert report.not_ready is True
    assert report.driver_status_valid is True
    assert report.mask == dc.FaultMask.HARDWARE
    assert report.STATUS1 == dc.MotorFaultCode_ff.OTSD
    assert report.STATUS2 == dc.MotorFaultCode_ss.NONE


def test_fault_overtemp_row():
    """§6: OVERTEMP(4), not READY, mask bit4, no driver status."""
    report = dc.decode_fault(frame("04 01 10 00 00 00 00 00"))
    assert report.fault_code is dc.FaultCode.OVERTEMP
    assert report.not_ready is True
    assert report.driver_status_valid is False
    assert report.mask == dc.FaultMask.OVERTEMP
    assert report.STATUS1 == dc.MotorFaultCode_ff.NONE
    assert report.STATUS2 == dc.MotorFaultCode_ss.NONE


# ---------------------------------------------------------------------------
# §7 Parameter responses (0x400 + node)
# ---------------------------------------------------------------------------
def test_param_read_active_ok():
    """§7: active pos_error_limit read back as 0.05."""
    response = dc.decode_parameter_response(frame("80 00 01 01 CD CC 4C 3D"))
    assert response.opcode is dc.ParamRespOpcode.GET_ACTIVE
    assert response.error_code is dc.ParamErrorCode.OK
    assert response.param_id is dc.ParamId.POS_ERROR_LIMIT
    assert response.value == pytest.approx(0.05)


def test_param_read_staged_ok():
    """§7: staged kp_pos read back as 20.0."""
    response = dc.decode_parameter_response(frame("81 00 07 01 00 00 A0 41"))
    assert response.opcode is dc.ParamRespOpcode.GET_STAGE
    assert response.param_id is dc.ParamId.KP_POS
    assert response.value == pytest.approx(20.0)


def test_param_write_ok():
    """§7: successful kp_pos write echoes the value."""
    response = dc.decode_parameter_response(frame("82 00 07 01 00 00 A0 41"))
    assert response.opcode is dc.ParamRespOpcode.WRITE
    assert response.error_code is dc.ParamErrorCode.OK
    assert response.value == pytest.approx(20.0)


def test_param_write_access_denied():
    """§7: node_id has no CAN write token (ACCESS = 3)."""
    response = dc.decode_parameter_response(frame("82 03 00 01 00 00 00 00"))
    assert response.error_code is dc.ParamErrorCode.ACCESS
    assert response.param_id is dc.ParamId.NODE_ID
    assert response.value == frame("00 00 00 00")


def test_param_write_out_of_range():
    """§7: pos_error_limit = 7.0 is rejected (RANGE = 5)."""
    response = dc.decode_parameter_response(frame("82 05 01 01 00 00 00 00"))
    assert response.error_code is dc.ParamErrorCode.RANGE
    assert response.param_id is dc.ParamId.POS_ERROR_LIMIT


def test_param_commit_ok():
    """§7: successful commit."""
    response = dc.decode_parameter_response(frame("83 00 00 00 00 00 00 00"))
    assert response.opcode is dc.ParamRespOpcode.COMMIT
    assert response.error_code is dc.ParamErrorCode.OK
    assert response.value == 0


def test_param_commit_apply_mismatch():
    """§7: commit failed with a grouped failure bitmap (APPLY = 11)."""
    response = dc.decode_parameter_response(frame("83 0B 00 00 10 00 00 00"))
    assert response.error_code is dc.ParamErrorCode.APPLY
    assert response.value == dc.FaultGroupBitmap.POS


def test_param_save_ok():
    """§7: successful save."""
    response = dc.decode_parameter_response(frame("84 00 00 00 00 00 00 00"))
    assert response.opcode is dc.ParamRespOpcode.SAVE
    assert response.error_code is dc.ParamErrorCode.OK


def test_param_save_not_idle():
    """§7: save rejected while not IDLE (NOT_IDLE = 8)."""
    response = dc.decode_parameter_response(frame("84 08 00 00 00 00 00 00"))
    assert response.error_code is dc.ParamErrorCode.NOT_IDLE
    assert response.value == frame("00 00 00 00")


# ---------------------------------------------------------------------------
# §8 Info response (0x480 + node)
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    ("data", "node_id"),
    [
        ("01 00 01 01 0F 01 00 00", 1),
        ("05 00 01 01 0F 01 00 00", 5),
    ],
)
def test_info_rows(data, node_id):
    """§8: firmware 1, hardware 1, capabilities 0x0F, protocol 1."""
    report = dc.decode_info(frame(data))
    assert report.node_id == node_id
    assert report.firmware_major == 1
    assert report.hardware_version == 1
    assert report.capabilities == 0x0F
    assert report.protocol_version == 0x01


# ---------------------------------------------------------------------------
# §9 Boot diagnostics (0x500 + node)
# ---------------------------------------------------------------------------
def test_boot_diag_ok_row():
    """§9: self test passed, not locked, motor_ready, detail 0."""
    report = dc.decode_boot_diag(frame("00 00 01 00 00 00 00 00"))
    assert report.code is dc.BootDiagCode.OK
    assert report.permanently_locked is False
    assert report.motor_ready is True
    assert report.detail == 0


def test_boot_diag_param_apply_row():
    """§9: PARAM_APPLY with grouped failure bitmap 0x00000010."""
    report = dc.decode_boot_diag(frame("01 01 00 00 10 00 00 00"))
    assert report.code is dc.BootDiagCode.PARAM_APPLY
    assert report.permanently_locked is True
    assert report.motor_ready is False
    assert report.detail == 0x00000010


def test_boot_diag_drv_self_check_row():
    """§9: DRV_SELF_CHECK with SC bitmap 0x00000002, not locked."""
    report = dc.decode_boot_diag(frame("07 00 01 00 02 00 00 00"))
    assert report.code is dc.BootDiagCode.DRV_SELF_CHECK
    assert report.permanently_locked is False
    assert report.motor_ready is True
    assert report.detail == 0x00000002


def test_boot_diag_undervoltage_row():
    """§9: UNDERVOLTAGE without a lock."""
    report = dc.decode_boot_diag(frame("06 00 01 00 00 00 00 00"))
    assert report.code is dc.BootDiagCode.UNDERVOLTAGE
    assert report.permanently_locked is False
    assert report.motor_ready is True


# ---------------------------------------------------------------------------
# §10 ENTER_BOOTLOADER rejection (0x580 + node)
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    ("data", "reason"),
    [
        ("0B 01 00 00 00 00 00 00", dc.BootloaderRejectReason.STATE_NOT_ALLOWED),
        ("0B 02 00 00 00 00 00 00", dc.BootloaderRejectReason.BACKUP_REGISTER),
    ],
)
def test_bootloader_reject_rows(data, reason):
    """§10: the only two documented rejection reasons."""
    report = dc.decode_bootloader_reject(frame(data))
    assert report.command == dc.CmdList.ENTER_BOOTLOADER
    assert report.reason is reason
