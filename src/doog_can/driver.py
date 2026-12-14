"""Provide an interface to control the motor over the CAN bus."""
import queue
import time

import can

from .constants import EstoAction, ParamOpcode
from .protocol import (
    BootDiagReport,
    BootloaderRejectReport,
    FaultReport,
    InfoReport,
    MITCommand,
    ParameterResponse,
    SlowStatusReport,
    StatusReport,
    build_broadcast_frame,
    build_clear_fault_frame,
    build_enter_bootloader_frame,
    build_get_boot_diag_frame,
    build_get_info_frame,
    build_get_status_frame,
    build_mit_frame,
    build_param_frame,
    build_set_estop_frame,
    build_set_mode_frame,
    build_set_node_id_frame,
    build_set_position_frame,
    build_set_speed_frame,
    decode_boot_diag,
    decode_bootloader_reject,
    decode_by_frame_id,
    decode_fast_status,
    decode_fault,
    decode_info,
    decode_mit,
    decode_parameter_response,
    decode_slow_status,
)
from .protocol import (
    IDError as IDError,  # re-exported for backwards compatibility
)


class Motor:
    """Control one FlowDrive node over the CAN bus.

    The class only builds and queues frames; transmitting and receiving is done
    by :class:`doog_can.sendrecv.Transmit_Threading` and
    :class:`doog_can.sendrecv.Receive_Threading`, whose queues are passed in.

    Args:
        send_message: Queue used to transmit outgoing messages.
        recv_dir: Per-node queues for fast status frames (``0x200 + node``).
        fault_msg_dict: Per-node queues for fault event frames
            (``0x300 + node``).
        node_id: ID of the motor node.
        param_queues: Optional per-node queues for parameter responses
            (``0x400 + node``).
        slow_msg_dict: Optional per-node queues for slow status frames
            (``0x280 + node``).
        info_dict: Optional per-node queues for info responses
            (``0x480 + node``).
        boot_diag_dict: Optional per-node queues for boot diagnostics
            (``0x500 + node``).
        bootloader_dict: Optional per-node queues for ENTER_BOOTLOADER
            rejections (``0x580 + node``).

    Any queue left as ``None`` simply makes the matching ``recv_*`` method
    return ``None``, so a caller only pays for the frame families it reads.
    """
    def __init__(
            self,
            send_message: queue.Queue[can.Message | None],
            recv_dir: dict[int, queue.Queue[can.Message]],
            fault_msg_dict: dict[int, queue.Queue[can.Message]],
            node_id: int,
            param_queues: dict[int, queue.Queue[can.Message]] | None = None,
            *,
            slow_msg_dict: dict[int, queue.Queue[can.Message]] | None = None,
            info_dict: dict[int, queue.Queue[can.Message]] | None = None,
            boot_diag_dict: dict[int, queue.Queue[can.Message]] | None = None,
            bootloader_dict: dict[int, queue.Queue[can.Message]] | None = None,
    ) -> None:
        """Initialize the motor controller."""
        self.node_id = node_id
        self.message = send_message
        self.recv_dir = recv_dir
        self.fault_msg_dict = fault_msg_dict
        self.param_queues = param_queues
        self.slow_msg_dict = slow_msg_dict
        self.info_dict = info_dict
        self.boot_diag_dict = boot_diag_dict
        self.bootloader_dict = bootloader_dict

    # ------------------------------------------------------------------
    # Plumbing
    # ------------------------------------------------------------------
    def send_message(self, msg: can.Message) -> None:
        """Queue a built message for transmission."""
        self.message.put(msg)

    def _queue(self, frame: tuple[int, bytes]) -> None:
        """Queue a ``(arbitration_id, data)`` pair returned by a builder."""
        self.send_message(self._message(frame))

    @staticmethod
    def _message(frame: tuple[int, bytes]) -> can.Message:
        """Turn a ``(arbitration_id, data)`` pair returned by a builder into a message."""
        frame_id, data = frame
        return can.Message(arbitration_id=frame_id, is_extended_id=False, data=data)

    @staticmethod
    def _get(
        msg_queue: queue.Queue[can.Message] | None,
        timeout: float | None,
    ) -> can.Message | None:
        """Pop the next message from a queue, honoring the timeout semantics."""
        if msg_queue is None:
            return None
        try:
            if timeout == 0:
                return msg_queue.get_nowait()
            if timeout is None:
                return msg_queue.get()
            return msg_queue.get(timeout=timeout)
        except queue.Empty:
            return None

    # ------------------------------------------------------------------
    # Motion commands
    # ------------------------------------------------------------------
    def build_mode_cmd(self, mode: int) -> can.Message:
        """Build SET_MODE (DLC 2).

        Args:
            mode: ``Mode.IDLE`` / ``Mode.SPEED`` / ``Mode.POSITION`` /
                ``Mode.MIT``.
        """
        return self._message(build_set_mode_frame(self.node_id, mode))

    def send_mode_cmd(self, mode: int) -> None:
        """Send SET_MODE (DLC 2)."""
        self._queue(build_set_mode_frame(self.node_id, mode))

    def build_speed_cmd(self, speed: float) -> can.Message:
        """Build SET_SPEED (DLC 3).

        Args:
            speed: Target speed in rad/s on the output side, 0.1 rad/s
                resolution. The firmware clamps at +-16 rad/s.
        """
        return self._message(build_set_speed_frame(self.node_id, speed))

    def send_speed_cmd(self, speed: float) -> None:
        """Send SET_SPEED (DLC 3)."""
        self._queue(build_set_speed_frame(self.node_id, speed))

    def build_position_cmd(self, position: float) -> can.Message:
        """Build SET_POSITION (DLC 5).

        Args:
            position: Target position in rad on the output side, 0.0001 rad
                resolution. The firmware clamps at the soft limits.
        """
        return self._message(build_set_position_frame(self.node_id, position))

    def send_position_cmd(self, position: float) -> None:
        """Send SET_POSITION (DLC 5)."""
        self._queue(build_set_position_frame(self.node_id, position))

    def build_estop_cmd(self, action: int = EstoAction.DAMP) -> can.Message:
        """Build SET_ESTOP (DLC 2).

        Args:
            action: ``EstoAction.DAMP`` / ``COAST`` / ``BRAKE``.
        """
        return self._message(build_set_estop_frame(self.node_id, action))

    def send_estop_cmd(self, action: int = EstoAction.DAMP) -> None:
        """Send SET_ESTOP (DLC 2)."""
        self._queue(build_set_estop_frame(self.node_id, action))

    def build_clear_fault_cmd(self) -> can.Message:
        """Build CLEAR_FAULT (DLC 1).

        The firmware only accepts it in DAMPING with ``recover_ready`` set; read
        the slow status first if you need to check that.
        """
        return self._message(build_clear_fault_frame(self.node_id))

    def send_clear_fault_cmd(self) -> None:
        """Send CLEAR_FAULT (DLC 1)."""
        self._queue(build_clear_fault_frame(self.node_id))

    def build_mit_cmd(
        self,
        q: float,
        v: float,
        kp: float,
        kd: float,
        tau: float,
    ) -> can.Message:
        """Build an MIT data frame (``0x110 + node``, DLC 8).

        All arguments are on the **motor shaft**; use
        :func:`doog_can.protocol.output_to_motor_axis` to convert output-side
        values first.
        """
        return self._message(build_mit_frame(self.node_id, q, v, kp, kd, tau))

    def send_mit_cmd(
        self,
        q: float,
        v: float,
        kp: float,
        kd: float,
        tau: float,
    ) -> None:
        """Send an MIT data frame (``0x110 + node``, DLC 8)."""
        self._queue(build_mit_frame(self.node_id, q, v, kp, kd, tau))

    def build_broadcast_cmd(self, data: bytes = b"\x00" * 8) -> can.Message:
        """Build the reserved broadcast frame (``0x080``); the node ignores it."""
        return self._message(build_broadcast_frame(data))

    def send_broadcast_cmd(self, data: bytes = b"\x00" * 8) -> None:
        """Send the reserved broadcast frame (``0x080``)."""
        self._queue(build_broadcast_frame(data))

    # ------------------------------------------------------------------
    # Node management and queries
    # ------------------------------------------------------------------
    def build_set_node_id_cmd(self, new_node_id: int) -> can.Message:
        """Build SET_NODE_ID (DLC 2).

        Raises:
            ValueError: The new node ID is outside 1..12.
        """
        return self._message(build_set_node_id_frame(self.node_id, new_node_id))

    def send_set_node_id_cmd(self, new_node_id: int) -> None:
        """Send SET_NODE_ID (DLC 2)."""
        self._queue(build_set_node_id_frame(self.node_id, new_node_id))

    def build_get_status_cmd(self) -> can.Message:
        """Build GET_STATUS (DLC 1); the reply is a fast status frame."""
        return self._message(build_get_status_frame(self.node_id))

    def send_get_status_cmd(self) -> None:
        """Send GET_STATUS (DLC 1)."""
        self._queue(build_get_status_frame(self.node_id))

    def build_get_info_cmd(self) -> can.Message:
        """Build GET_INFO (DLC 1); the reply arrives on ``0x480 + node``."""
        return self._message(build_get_info_frame(self.node_id))

    def send_get_info_cmd(self) -> None:
        """Send GET_INFO (DLC 1)."""
        self._queue(build_get_info_frame(self.node_id))

    def build_get_boot_diag_cmd(self) -> can.Message:
        """Build GET_BOOT_DIAG (DLC 1); the reply arrives on ``0x500 + node``."""
        return self._message(build_get_boot_diag_frame(self.node_id))

    def send_get_boot_diag_cmd(self) -> None:
        """Send GET_BOOT_DIAG (DLC 1)."""
        self._queue(build_get_boot_diag_frame(self.node_id))

    def build_enter_bootloader_cmd(self) -> can.Message:
        """Build ENTER_BOOTLOADER (DLC 5, ``0B 46 4C 55 50``).

        There is no success acknowledgement; a refusal arrives on
        ``0x580 + node``.
        """
        return self._message(build_enter_bootloader_frame(self.node_id))

    def send_enter_bootloader_cmd(self) -> None:
        """Send ENTER_BOOTLOADER (DLC 5)."""
        self._queue(build_enter_bootloader_frame(self.node_id))

    # ------------------------------------------------------------------
    # Parameter transactions
    # ------------------------------------------------------------------
    def build_param_cmd(
        self,
        opcode: int,
        param_id: int | None = None,
        value: float | None = None,
        validate: bool = False,
    ) -> can.Message:
        """Build a SET_PARAM frame (DLC 4, or 8 for WRITE).

        Args:
            opcode: Operation from :class:`ParamOpcode`.
            param_id: Parameter identifier, required by reads and WRITE.
            value: New value, required by WRITE.
            validate: Reject read-only/out-of-range writes on the host instead
                of letting the firmware answer with ACCESS/RANGE.
        """
        return self._message(
            build_param_frame(
                self.node_id, opcode, param_id, value, validate=validate
            )
        )

    def send_param_cmd(
        self,
        opcode: int,
        param_id: int | None = None,
        value: float | None = None,
        validate: bool = False,
    ) -> None:
        """Send a SET_PARAM frame."""
        self._queue(
            build_param_frame(
                self.node_id, opcode, param_id, value, validate=validate
            )
        )

    def read_param(
        self,
        param_id: int,
        staged: bool = False,
        timeout: float | None = None,
    ) -> ParameterResponse | None:
        """Read a parameter and wait for its matching response.

        Args:
            param_id: Parameter identifier from :class:`ParamId`.
            staged: Read the staged (temporary) value instead of the active one.
            timeout: Seconds to wait. ``None`` blocks until a matching response
                arrives.

        Returns:
            The matching response, or ``None`` on timeout.
        """
        opcode = ParamOpcode.GET_STAGE if staged else ParamOpcode.GET_ACTIVE
        self.send_param_cmd(opcode, param_id)

        deadline = None if timeout is None else time.monotonic() + timeout
        while True:
            remaining = None if deadline is None else deadline - time.monotonic()
            if remaining is not None and remaining <= 0:
                return None
            # Responses for other parameters can be interleaved on the same
            # queue; skip them instead of failing the read.
            response = self.recv_parameter_response(timeout=remaining)
            if response is None:
                return None
            if int(response.param_id) == int(param_id):
                return response

    def write_param(self, param_id: int, value: float, validate: bool = True) -> None:
        """Stage a new parameter value (requires :meth:`commit` to take effect).

        Args:
            param_id: Parameter identifier from :class:`ParamId`.
            value: New value, encoded as f32 or u32 according to the table.
            validate: Check access and range on the host first.

        Raises:
            ValueError: ``validate`` is set and the write is not allowed.
        """
        self.send_param_cmd(ParamOpcode.WRITE, param_id, value, validate=validate)

    def commit(self) -> None:
        """Validate and publish all staged parameter values (``0x03``)."""
        self.send_param_cmd(ParamOpcode.COMMIT)

    def save(self) -> None:
        """Persist the active values to flash (``0x04``); requires IDLE."""
        self.send_param_cmd(ParamOpcode.SAVE)

    # ------------------------------------------------------------------
    # Receiving
    # ------------------------------------------------------------------
    def recv_message(self, timeout: float | None = 0.0) -> can.Message | None:
        """Return the next raw fast status frame for this node.

        Args:
            timeout: Seconds to wait for a frame. ``0`` returns immediately and
                ``None`` blocks until a frame arrives.
        """
        return self._get(self.recv_dir.get(self.node_id), timeout)

    def recv_status(self, timeout: float | None = 0.0) -> StatusReport | None:
        """Receive and decode the next fast status frame for this node."""
        msg = self.recv_message(timeout)
        if msg is None:
            return None
        return self.decode_status(msg.data)

    def recv_slow_status(self, timeout: float | None = 0.0) -> SlowStatusReport | None:
        """Receive and decode the next slow status frame for this node."""
        return self._recv_decoded(
            self.slow_msg_dict, self.decode_slow_status, timeout
        )

    def recv_fault(self, timeout: float | None = 0.0) -> FaultReport | None:
        """Receive and decode the next fault event frame for this node."""
        return self._recv_decoded(self.fault_msg_dict, self.decode_fault, timeout)

    def recv_parameter_response(
        self, timeout: float | None = 0.0
    ) -> ParameterResponse | None:
        """Receive and decode the next parameter response for this node."""
        return self._recv_decoded(
            self.param_queues, self.decode_param_response, timeout
        )

    def recv_info(self, timeout: float | None = 0.0) -> InfoReport | None:
        """Receive and decode the next info response for this node."""
        return self._recv_decoded(self.info_dict, self.decode_info, timeout)

    def recv_boot_diag(self, timeout: float | None = 0.0) -> BootDiagReport | None:
        """Receive and decode the next boot diagnostic for this node."""
        return self._recv_decoded(
            self.boot_diag_dict, self.decode_boot_diag, timeout
        )

    def recv_bootloader_reject(
        self, timeout: float | None = 0.0
    ) -> BootloaderRejectReport | None:
        """Receive and decode the next ENTER_BOOTLOADER rejection."""
        return self._recv_decoded(
            self.bootloader_dict, self.decode_bootloader_reject, timeout
        )

    def _recv_decoded(self, queues: queue.Queue[can.Message] | None, decoder, timeout: float):
        """Pop from ``queues[node_id]`` and run ``decoder`` on the payload."""
        if queues is None:
            return None
        msg = self._get(queues.get(self.node_id), timeout)
        if msg is None:
            return None
        return decoder(msg.data)

    def get_status(self, timeout: float | None = 0.1) -> StatusReport | None:
        """Send GET_STATUS and wait for the fast status reply."""
        self.send_get_status_cmd()
        return self.recv_status(timeout)

    def get_slow_status(self, timeout: float | None = 0.1) -> SlowStatusReport | None:
        """Send GET_STATUS and wait for the slow status reply.

        The firmware only sends the slow frame while a fault is latched, so a
        ``None`` result usually means "no fault", not "no answer".
        """
        self.send_get_status_cmd()
        return self.recv_slow_status(timeout)

    def get_info(self, timeout: float | None = 0.1) -> InfoReport | None:
        """Send GET_INFO and wait for the info response."""
        self.send_get_info_cmd()
        return self.recv_info(timeout)

    def get_boot_diag(self, timeout: float | None = 0.1) -> BootDiagReport | None:
        """Send GET_BOOT_DIAG and wait for the diagnostic response."""
        self.send_get_boot_diag_cmd()
        return self.recv_boot_diag(timeout)

    # ------------------------------------------------------------------
    # Decoding
    # ------------------------------------------------------------------
    @staticmethod
    def decode_status(msgdata: bytes | bytearray) -> StatusReport:
        """Decode a fast status frame."""
        return decode_fast_status(bytes(msgdata))

    @staticmethod
    def decode_slow_status(msgdata: bytes | bytearray) -> SlowStatusReport:
        """Decode a slow status frame."""
        return decode_slow_status(bytes(msgdata))

    @staticmethod
    def decode_fault(msgdata: bytes | bytearray) -> FaultReport:
        """Decode a fault event frame."""
        return decode_fault(bytes(msgdata))

    @staticmethod
    def decode_param_response(msgdata: bytes | bytearray) -> ParameterResponse:
        """Decode a parameter response frame."""
        return decode_parameter_response(bytes(msgdata))

    @staticmethod
    def decode_info(msgdata: bytes | bytearray) -> InfoReport:
        """Decode an info response frame."""
        return decode_info(bytes(msgdata))

    @staticmethod
    def decode_boot_diag(msgdata: bytes | bytearray) -> BootDiagReport:
        """Decode a boot diagnostic frame."""
        return decode_boot_diag(bytes(msgdata))

    @staticmethod
    def decode_bootloader_reject(msgdata: bytes | bytearray) -> BootloaderRejectReport:
        """Decode an ENTER_BOOTLOADER rejection frame."""
        return decode_bootloader_reject(bytes(msgdata))

    @staticmethod
    def decode_mit(msgdata: bytes | bytearray) -> MITCommand:
        """Decode an MIT data frame."""
        return decode_mit(bytes(msgdata))

    def decode(self, frame_id: int, msgdata: bytes | bytearray):
        """Decode a frame according to the family its arbitration ID belongs to."""
        return decode_by_frame_id(self.node_id, frame_id, bytes(msgdata))
