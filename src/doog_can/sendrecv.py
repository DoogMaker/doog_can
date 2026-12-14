"""Run the CAN transmit and receive threads.

Frames are classified by arbitration ID family and distributed into one queue
per node, so every motor only ever pops frames that belong to it.
"""
import queue
import threading

import can

from .constants import (
    FAST_FRAME_ID_BASE,
    FEEDBACK_BOOT_DIAG_ID_BASE,
    FEEDBACK_BOOTLOADER_ID_BASE,
    FEEDBACK_FAULT_ID_BASE,
    FEEDBACK_INFO_ID_BASE,
    FEEDBACK_PARAM_ID_BASE,
    NODE_ID_MAX,
    NODE_ID_MIN,
    SLOW_FRAME_ID_BASE,
)
from .protocol import frame_kind

#: Depth of the event queues (faults and parameter responses must not be lost).
MAXSIZE = 100


def _put_latest(target: queue.Queue[can.Message], msg: can.Message) -> None:
    """Store ``msg``, dropping the previous value when the queue is full.

    Used for periodic state frames (fast and slow status) where only the most
    recent sample is interesting.
    """
    try:
        target.get_nowait()
    except queue.Empty:
        pass
    target.put_nowait(msg)


class Transmit_Threading(threading.Thread):
    """Transmit messages over a CAN bus from a background queue.

    Messages are pushed into ``messages`` and sent by the ``run`` loop, keeping
    all bus writes on a single thread.
    """
    def __init__(self, bus: can.BusABC) -> None:
        """Initialize the transmit thread and its message queue."""
        super().__init__(name="Transmit_Threading", daemon=True)
        self._bus: can.BusABC = bus
        self.messages: queue.Queue[can.Message | None] = queue.Queue(maxsize=MAXSIZE)

    def transmit_slot(self, msg: can.Message) -> None:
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

    Every documented feedback family gets its own dictionary of per-node
    queues, keyed by node ID:

    ==================  ====================  ==============================
    Family              Frame ID              Attribute
    ==================  ====================  ==============================
    fast status         0x200 + node          ``msg_dict`` (latest only)
    slow status         0x280 + node          ``slow_msg_dict``
    fault event         0x300 + node          ``fault_msg_dict``
    parameter response  0x400 + node          ``param_resp_dict``
    info response       0x480 + node          ``info_dict``
    boot diagnostic     0x500 + node          ``boot_diag_dict``
    bootloader reject   0x580 + node          ``bootloader_dict``
    ==================  ====================  ==============================

    ``msg_dict`` keeps only the newest fast status frame because that family is
    periodic; the event families keep up to :data:`MAXSIZE` entries.
    """
    def __init__(self, bus: can.BusABC) -> None:
        """Initialize the receive thread and per-node message queues."""
        super().__init__(name="Receive_Threading", daemon=True)
        self._bus = bus
        self.running_event = threading.Event()
        self.msg_dict: dict[int, queue.Queue[can.Message]] = {
            node_id: queue.Queue(maxsize=1)
            for node_id in range(NODE_ID_MIN, NODE_ID_MAX + 1)
        }
        self.slow_msg_dict: dict[int, queue.Queue[can.Message]] = {
            node_id: queue.Queue(maxsize=4)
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
        self.info_dict: dict[int, queue.Queue[can.Message]] = {
            node_id: queue.Queue(maxsize=4)
            for node_id in range(NODE_ID_MIN, NODE_ID_MAX + 1)
        }
        self.boot_diag_dict: dict[int, queue.Queue[can.Message]] = {
            node_id: queue.Queue(maxsize=4)
            for node_id in range(NODE_ID_MIN, NODE_ID_MAX + 1)
        }
        self.bootloader_dict: dict[int, queue.Queue[can.Message]] = {
            node_id: queue.Queue(maxsize=4)
            for node_id in range(NODE_ID_MIN, NODE_ID_MAX + 1)
        }
        # family -> (arbitration ID base, per-node queues, is_periodic_state)
        self._routing: dict[str, tuple[int, dict[int, queue.Queue[can.Message]], bool]] = {
            "fast": (FAST_FRAME_ID_BASE, self.msg_dict, True),
            "slow": (SLOW_FRAME_ID_BASE, self.slow_msg_dict, True),
            "fault": (FEEDBACK_FAULT_ID_BASE, self.fault_msg_dict, False),
            "parameter": (FEEDBACK_PARAM_ID_BASE, self.param_resp_dict, False),
            "info": (FEEDBACK_INFO_ID_BASE, self.info_dict, False),
            "boot_diag": (FEEDBACK_BOOT_DIAG_ID_BASE, self.boot_diag_dict, False),
            "bootloader": (FEEDBACK_BOOTLOADER_ID_BASE, self.bootloader_dict, False),
        }

    def _filter(self, msg: can.Message) -> None:
        """Classify a frame by its ID family and route it to the matching queue.

        Unknown IDs are ignored, so a bus shared with other equipment is fine.
        """
        kind = frame_kind(msg.arbitration_id)
        if kind is None:
            return
        base, queues, latest = self._routing[kind]
        node_id = msg.arbitration_id - base
        target = queues[node_id]
        if latest:
            _put_latest(target, msg)
        else:
            target.put_nowait(msg)

    def run(self) -> None:
        """Receive loop: read frames and route them into the queues."""
        while self.running_event.is_set():
            msg: can.Message | None = self._bus.recv(timeout=0.05)
            if msg is None:
                continue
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
