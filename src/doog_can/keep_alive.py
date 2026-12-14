"""Periodically send keep-alive frames to a range of motor nodes."""
import threading
import time

import can

from .constants import (
    ALIVE_TIMEOUT_MS,
    KEEPALIVE_INIT_STAGGER_MS,
    KEEPALIVE_TICK_MS,
    NODE_ID_MAX,
    NODE_ID_MIN,
)
from .protocol import build_get_status_frame
from .sendrecv import Transmit_Threading


class KeepAlive:
    """Send keep-alive heartbeats to a contiguous range of motor nodes.

    Every node owns an independent deadline that is refreshed after each send,
    so a slow or failing node never delays the heartbeat of another node. The
    scheduling loop mirrors ``send_thread`` in the Rust reference
    implementation: a 2 ms tick, a 15 ms heartbeat per node, and a 1 ms start
    offset per node id.

    The heartbeat is ``GET_STATUS`` (``07``, DLC 1): it is the frame that
    refreshes the firmware comm-alive watchdog and it doubles as the status
    poll. The reserved broadcast frame (``0x080``) does **not** refresh the
    watchdog and must not be used here.

    Args:
        start_number: First node ID included in the keep-alive range.
        stop_number: Last node ID included in the keep-alive range.
        send_threading: Transmit thread the heartbeat frames are queued into.
        all_period: Heartbeat interval of a single node in seconds. Defaults to
            ``ALIVE_TIMEOUT_MS`` (15 ms) and does not depend on the number of
            nodes kept alive.

    Note:
        Sending errors are ignored on purpose: a heartbeat is best effort and
        the next interval simply retries it.
    """
    def __init__(self,
        start_number: int,
        stop_number: int,
        send_threading: Transmit_Threading,
        all_period:float = ALIVE_TIMEOUT_MS / 1000) -> None:
        """Initialize the keep-alive range, interval, and transmit channel."""
        # 检查 start_number stop_number 是否有效
        if stop_number - start_number < 0:
            raise ValueError("number not alive")
        if not (NODE_ID_MIN <= start_number <= stop_number <= NODE_ID_MAX):
            raise ValueError("number not alive")

        self._start_number: int = start_number
        self._stop_number: int = stop_number
        self._interval: float = float(all_period)
        self._thread: threading.Thread | None = None
        self._running: bool = False
        self.send_threading = send_threading

    def _send_msg(self) -> None:
        """Send keep-alive frames on a per-node deadline until stopped.

        Runs in the background thread. Both the loop body and the individual
        sends are guarded so that a transient failure never kills the thread;
        the missed heartbeat is retried on the next interval.
        """
        tick: float = KEEPALIVE_TICK_MS / 1000
        stagger: float = KEEPALIVE_INIT_STAGGER_MS / 1000
        interval: float = self._interval

        try:
            # Offset the start by node id so that higher ids become due earlier
            # and the nodes never fire in the same tick.
            # 记录当前时间锚点
            base: float = time.perf_counter()
            # 初始化所有node_id的 last_sent表
            # last_sent: [int, float], id + time
            last_sent: dict[int, float] = {
                node_id: base - node_id * stagger
                for node_id in range(self._start_number, self._stop_number + 1)
            }

            while self._running:
                time.sleep(tick)
                # 计算当前时间锚点
                now: float = time.perf_counter()
                for node_id in range(self._start_number, self._stop_number + 1):
                    if not self._running:
                        break
                    if now - last_sent[node_id] < interval:
                    # 如果当前时间-之前记录时间 < 间隔
                    # 跳出
                        continue
                    try:
                        frame_id, data = build_get_status_frame(node_id)
                        self.send_threading.transmit_slot( # type: ignore
                            can.Message(arbitration_id=frame_id, is_extended_id=False, data=data) # type: ignore
                        )
                    except Exception:
                        pass
                    # 刷新 last_sent
                    last_sent[node_id] = time.perf_counter()
        except Exception:
            pass

    def _go(self) -> None:
        """Spawn and start the background keep-alive thread."""
        self._thread = threading.Thread(
            target=self._send_msg, daemon=True, name="doog_can-keepalive"
        )
        self._thread.start()

    def start(self) -> None:
        """Start the keep-alive loop if it is not already running."""
        if self._thread is not None and self._thread.is_alive():
            return
        self._running = True
        self._go()

    def stop(self) -> None:
        """Stop the keep-alive loop and join the background thread."""
        self._running = False
        if self._thread is not None:
            self._thread.join()
            self._thread = None

    def is_running(self) -> bool:
        """Return whether the keep-alive loop is currently active.

        Returns:
            True if the background thread is alive and running.
        """
        return self._thread is not None and self._thread.is_alive() and self._running
