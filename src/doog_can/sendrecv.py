import queue
import threading

import can

from doog_can.protocol import decode_faultcode

from .constants import (
    FEEDBACK_FAULT_ID_BASE,
    FEEDBACK_FRAME_ID_BASE,
    FEEDBACK_PARAM_ID_BASE,
    NODE_ID_MAX,
    NODE_ID_MIN,
)

from .protocol import (
    FaultReport,
)

MAXSIZE = 100

# Inclusive arbitration ID ranges of the three feedback frame families.
STATUS_FRAME_ID_MIN = FEEDBACK_FRAME_ID_BASE + NODE_ID_MIN
STATUS_FRAME_ID_MAX = FEEDBACK_FRAME_ID_BASE + NODE_ID_MAX

FAULT_FRAME_ID_MIN = FEEDBACK_FAULT_ID_BASE + NODE_ID_MIN
FAULT_FRAME_ID_MAX = FEEDBACK_FAULT_ID_BASE + NODE_ID_MAX

PARAM_FRAME_ID_MIN = FEEDBACK_PARAM_ID_BASE + NODE_ID_MIN
PARAM_FRAME_ID_MAX = FEEDBACK_PARAM_ID_BASE + NODE_ID_MAX


class Transmit_Threading(threading.Thread):
    """Transmit messages over a CAN bus from a background queue.

    Messages are pushed into ``messages`` and sent by the ``run`` loop, keeping
    all bus writes on a single thread.
    """
    def __init__(self, bus:can.BusABC) -> None:
        """Initialize the transmit thread and its message queue."""
        super().__init__(name = "Transmit_Threading", daemon=True)
        self._bus: can.BusABC = bus
        self.messages: queue.Queue[can.Message | None] = queue.Queue(maxsize=MAXSIZE)


    def transmit_slot(self, msg:can.Message) -> None:
        """Queue a message for transmission."""
        self.messages.put(msg)

    def run(self) -> None:
        """Send queued messages until a stop sentinel is received."""
        try:
            while True:
                msg: can.Message | None = self.messages.get()
                if msg is None:
                    break
                self._bus.send(msg)
        except Exception as e:
            print(f"Bus Err: {e}")

    def my_start(self) -> None:
        """Start the transmit thread."""
        self.start()

    def my_stop(self) -> None:
        """Stop the transmit thread and wait for it to finish."""
        self.messages.put(None)
        self.join()


class Receive_Threading(threading.Thread):
    """Receive frames from a CAN bus and distribute them to per-node queues.

    Incoming frames are classified by their ID family (status ``0x2xx``, fault
    ``0x3xx``, parameter response ``0x4xx``) and pushed into the matching
    per-node queue.
    """
    def __init__(self, bus:can.BusABC):
        """Initialize the receive thread and per-node message queues."""
        super().__init__(name = "Receive_Threading", daemon=True)
        self._bus = bus
        self.running_event = threading.Event()
        self.msg_dict: dict[int, queue.Queue[can.Message]] = {
            node_id: queue.Queue(maxsize=1)
            for node_id in range(NODE_ID_MIN, NODE_ID_MAX + 1)
        }
        self.fault_msg_dict: dict[int, queue.Queue[can.Message]] = {
            node_id: queue.Queue(maxsize=MAXSIZE)
            for node_id in range(NODE_ID_MIN, NODE_ID_MAX + 1)
        }
        self.param_resp_dict: dict[int, queue.Queue[can.Message]] = {
            node_id: queue.Queue(maxsize=MAXSIZE)
            for node_id in range(NODE_ID_MIN, NODE_ID_MAX + 1)
        }


    def _filter(self, msg: can.Message) -> None:
        """Classify a frame by its ID family and route it to the matching queue."""
        frame_id = msg.arbitration_id
        if STATUS_FRAME_ID_MIN <= frame_id <= STATUS_FRAME_ID_MAX:
            node_id = frame_id - FEEDBACK_FRAME_ID_BASE
            target = self.msg_dict[node_id]
            try:
                target.get_nowait()
            except queue.Empty:
                pass
            target.put_nowait(msg)
            return
        elif FAULT_FRAME_ID_MIN <= frame_id <= FAULT_FRAME_ID_MAX:
            node_id = frame_id - FEEDBACK_FAULT_ID_BASE
            fault_return: FaultReport = decode_faultcode(bytes(msg))
            print(f"ID: {node_id} Fault: {fault_return.fault_code.name} {fault_return.STATUS1.name} {fault_return.STATUS2.name}")
            return
        elif PARAM_FRAME_ID_MIN <= frame_id <= PARAM_FRAME_ID_MAX:
            node_id = frame_id - FEEDBACK_PARAM_ID_BASE
            target = self.param_resp_dict
        else:
            return
        target[node_id].put(msg)

    def run(self) -> None:
        """Receive loop: read frames and route them into the queues."""
        while self.running_event.is_set():
            msg: can.Message | None = self._bus.recv(timeout=0.05)
            if msg is not None:
                try:
                    self._filter(msg)
                except queue.Full:
                    continue

    def my_start(self) -> None:
        """Start the receive loop and the background thread."""
        self.running_event.set()
        self.start()

    def my_stop(self) -> None:
        """Stop the receive loop and wait for the thread to finish."""
        self.running_event.clear()
        self.join()
