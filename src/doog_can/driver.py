"""Provide an interface to control the motor over the CAN bus"""
import queue
import time
import can

from .constants import (
    CmdList,
    ParamOpcode,
)
from .protocol import (
    FaultReport,
    ParameterResponse,
    StatusReport,
    build_frame,
    build_parameter_frame,
    build_set_node_number_frame,
    decode_by_frame_id,
    decode_faultcode,
    decode_frame,
    decode_parameter_response,
    feedback_fault_id,
    feedback_frame_id,
    feedback_param_id,
)
from .protocol import (
    IDError as IDError,  # re-exported for backwards compatibility
)


class Motor:
    """Control a motor over the CAN bus.

    Args:
        send_message: Queue used to transmit outgoing messages.
        recv_dir: Per-node queues for incoming status frames.
        fault_msg_dict: Per-node queues for incoming fault frames.
        node_id: ID of the motor node.
        param_queues: Optional per-node queues for parameter responses. When
            omitted, parameter responses are not received and
            :meth:`recv_parameter_response` always returns ``None``.
    """
    def __init__(
            self, send_message: queue.Queue[can.Message | None],
            recv_dir: dict[int, queue.Queue[can.Message]],
            fault_msg_dict: dict[int, queue.Queue[can.Message]],
            node_id: int,
            param_queues: dict[int, queue.Queue[can.Message]] | None = None) -> None:
        """Initialize the move controller."""
        self.node_id = node_id
        self._status_frame_id = feedback_frame_id(node_id)
        self._fault_frame_id = feedback_fault_id(node_id)
        self._param_frame_id = feedback_param_id(node_id)
        self.message = send_message
        self.recv_dir = recv_dir
        self.fault_msg_dict = fault_msg_dict
        self.param_queues = param_queues


    def _msg_build(self, cmd: int, value: float = 0) -> can.Message:
        """Build a CAN message for the given command"""
        frame_id, data = build_frame(self.node_id, cmd, value)
        msg: can.Message = can.Message(arbitration_id=frame_id, is_extended_id=False, data=data)
        return msg

    def send_message(self, msg: can.Message) -> None:
        """Queue a built message for transmission."""
        self.message.put(msg)

    def recv_message(self, timeout: float | None = 0.0) -> can.Message | None:
        """Return the next status frame for this node.

        Args:
            timeout: Seconds to wait for a frame. ``0`` returns immediately and
                ``None`` blocks until a frame arrives.

        Returns:
            The received frame, or ``None`` if none arrived in time.
        """
        return self._get(self.recv_dir.get(self.node_id), timeout)

    def get_rad_current(self, timeout: float | None = 0.0) -> tuple[float , float] | None:
        """Get now rad and current for motor

        Args:
            time: Second to wait for a frame. ''0'' returns immediately and
                ''None'' blocks until a frame arrives

        Returns:
            the received frame, or ''None'' if none arrived in time.
        """
        can_frame: can.Message | None = self._get(self.recv_dir.get(self.node_id), timeout)
        if can_frame is not None:
            msg: bytes = bytes(can_frame)
            return self.decode_ask_status(msg).now_rad, self.decode_ask_status(msg).current
        else:
            print("Err in get_rad_current")
            return None

    @staticmethod
    def _get(
        msg_queue: queue.Queue[can.Message] | None,
        timeout: float | None) -> can.Message | None:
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
    # Speed / voltage / mode / direction / torque / position
    # ------------------------------------------------------------------
    def build_speed_cmd(self, value: float) -> can.Message:
        """Build a speed command.

        Args:
            value: Target speed in rad/s.
        """
        return self._msg_build(CmdList.TARGET_SPEED, value)

    def send_speed_cmd(self, value: float) -> None:
        """Send a speed command."""
        self.send_message(self.build_speed_cmd(value))


    def build_openloop_voltage_cmd(self, value: float) -> can.Message:
        """Build an open-loop voltage command.

        Args:
            value: Target voltage in V.
        """
        return self._msg_build(CmdList.OPENLOOP_VOLTAGE, value)

    def send_openloop_voltage_cmd(self, value: float) -> None:
        """Send an open-loop voltage command."""
        self.send_message(self.build_openloop_voltage_cmd(value))


    def build_switch_mode_cmd(self, value: int) -> can.Message:
        """Build a mode switch command.

        Args:
            value: Target mode.

                0  IDLE                 No output.
                1  open-loop            Open-loop voltage/speed drive.
                2  align                Two-step rotor alignment.
                3  closed-loop torque    With Iq directly commanded.
                4  closed-loop speed     Speed loop -> current loop.
                5  closed-loop position  Position loop -> speed loop -> current loop.
        """
        return self._msg_build(CmdList.SWITCH_MODELS, value)

    def send_switch_mode_cmd(self, value: int) -> None:
        """Send a mode switch command."""
        self.send_message(self.build_switch_mode_cmd(value))


    def build_direction_cmd(self, value: int) -> can.Message:
        """Build a direction command.

        Args:
            value: 0 forward, 1 reverse.
        """
        return self._msg_build(CmdList.SET_DIRECTION, value)

    def send_direction_cmd(self, value: int) -> None:
        """Send a direction command."""
        self.send_message(self.build_direction_cmd(value))


    def build_torque_cmd(self, value: float) -> can.Message:
        """Build a torque command.

        Args:
            value: Target torque in N*m.
        """
        return self._msg_build(CmdList.TARGET_TORQUE, value)

    def send_torque_cmd(self, value: float) -> None:
        """Send a torque command."""
        self.send_message(self.build_torque_cmd(value))


    def build_target_state_cmd(self, value: float) -> can.Message:
        """Build a target position command.

        Args:
            value: Target position in rad.
        """
        return self._msg_build(CmdList.TARGET_STATE, value)

    def send_target_state_cmd(self, value: float) -> None:
        """Send a target position command."""
        self.send_message(self.build_target_state_cmd(value))


    # ------------------------------------------------------------------
    # Housekeeping commands
    # ------------------------------------------------------------------
    def build_keepalive_cmd(self) -> can.Message:
        """Build a keep-alive command."""
        return self._msg_build(CmdList.KEEPALIVE)

    def send_keepalive_cmd(self) -> None:
        """Send a keep-alive command."""
        self.send_message(self.build_keepalive_cmd())


    def build_ask_status_cmd(self) -> can.Message:
        """Build an ask-status command."""
        return self._msg_build(CmdList.ASKSTATUS)

    def send_ask_status_cmd(self) -> None:
        """Send an ask-status command."""
        self.send_message(self.build_ask_status_cmd())


    def build_set_node_number_cmd(self, new_node_id: int) -> can.Message:
        """Build a command that reassigns this motor's node ID.

        Args:
            new_node_id: Node ID the motor should switch to.

        Returns:
            The built message.

        Raises:
            ValueError: The new node ID is outside the supported range.
        """
        frame_id, data = build_set_node_number_frame(self.node_id, new_node_id)
        return can.Message(arbitration_id=frame_id, is_extended_id=False, data=data)

    def send_set_node_number_cmd(self, new_node_id: int) -> None:
        """Send a set-node-number command."""
        self.send_message(self.build_set_node_number_cmd(new_node_id))


    # ------------------------------------------------------------------
    # General parameter access
    # ------------------------------------------------------------------
    def build_parameter_cmd(
        self,
        opcode: int,
        param_id: int | None = None,
        value: float | None = None,
    ) -> can.Message:
        """Build a GENERAL_PARAMETERS command.

        Args:
            opcode: Operation from :class:`ParamOpcode`.
            param_id: Parameter identifier from :class:`ParamId`, if any.
            value: New value for write operations, if any.
        """
        frame_id, data = build_parameter_frame(self.node_id, opcode, param_id, value)
        return can.Message(arbitration_id=frame_id, is_extended_id=False, data=data)

    def send_parameter_cmd(
        self,
        opcode: int,
        param_id: int | None = None,
        value: float | None = None,
    ) -> None:
        """Send a GENERAL_PARAMETERS command."""
        self.send_message(self.build_parameter_cmd(opcode, param_id, value))

    def read_param(
        self,
        param_id: int,
        staged: bool = False,
        timeout: float | None = None,
    ) -> ParameterResponse | None:
        """Read a parameter and wait for its response.

        Args:
            param_id: Parameter identifier from :class:`ParamId`.
            staged: Read the staged (temporary) value instead of the effective
                one.
            timeout: Seconds to wait. ``None`` blocks until a matching response
                arrives.

        Returns:
            The matching response, or ``None`` on timeout.
        """
        opcode = ParamOpcode.READ_TEMPORARY if staged else ParamOpcode.READ_EFFECTIVE
        self.send_parameter_cmd(opcode, param_id)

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
            if response.param_id == param_id:
                return response

    def write_param(self, param_id: int, value: float) -> None:
        """Stage a new parameter value (requires :meth:`submit` to take effect)."""
        self.send_parameter_cmd(ParamOpcode.WRITE_TEMPORARY, param_id, value)

    def submit(self) -> None:
        """Apply all staged parameter values."""
        self.send_parameter_cmd(ParamOpcode.SUBMIT)

    def save(self) -> None:
        """Persist the effective parameter values to flash."""
        self.send_parameter_cmd(ParamOpcode.SAVE)

    def reset_default(self) -> None:
        """Restore factory default parameters."""
        self.send_parameter_cmd(ParamOpcode.RESET_DEFAULT)


    # ------------------------------------------------------------------
    # Decoding
    # ------------------------------------------------------------------
    @staticmethod
    def decode_ask_status(self, msgdata: bytes | bytearray) -> StatusReport:
        """Decode a status frame."""
        return decode_frame(bytes(msgdata))

    @staticmethod
    def decode_fault_code(self, msgdata: bytes | bytearray) -> FaultReport:
        """Decode a fault frame."""
        return decode_faultcode(bytes(msgdata))

    @staticmethod
    def decode_param_response(self, msgdata: bytes | bytearray) -> ParameterResponse:
        """Decode a parameter response frame."""
        return decode_parameter_response(bytes(msgdata))

    def decode(self, frame_id: int, msgdata: bytes | bytearray) -> StatusReport | FaultReport | ParameterResponse | None:
        """Decode a frame according to the family its arbitration ID belongs to."""
        return decode_by_frame_id(self.node_id, frame_id, bytes(msgdata))

    def recv_status(self, timeout: float | None = 0.0) -> StatusReport | None:
        """Receive and decode the next status frame for this node."""
        msg = self.recv_message(timeout)
        if msg is None:
            return None
        return self.decode_ask_status(msg.data)

    def decode_normal_code(self) -> StatusReport | None:
        """Receive and decode the next status frame (legacy name)."""
        return self.recv_status()

    def recv_parameter_response(self, timeout: float | None = 0.0) -> ParameterResponse | None:
        """Receive and decode the next parameter response for this node."""
        if self.param_queues is None:
            return None
        msg = self._get(self.param_queues.get(self.node_id), timeout)
        if msg is None:
            return None
        return self.decode_param_response(msg.data)

    def recv_fault(self, timeout: float | None = 0.0) -> FaultReport | None:
        """Receive and decode the next fault frame for this node."""
        msg = self._get(self.fault_msg_dict.get(self.node_id), timeout)
        if msg is None:
            return None
        return self.decode_fault_code(msg.data)

    def check_motors(self) -> FaultReport | None:
        """Decode and return the next fault frame across all nodes, if any."""
        for node_id, msg_queue in self.fault_msg_dict.items():
            if node_id != self.node_id:
                continue
            msg = self._get(msg_queue, 0)
            if msg is not None:
                return self.decode_fault_code(msg.data)
        return None
