"""Provide helpers to create and tear down CAN bus transports."""
import can


def can_init(mycan: str) -> can.BusABC:
    """Open the real CAN bus interface (socketcan channel can0).

    Args:
        mycan: "can0" / "can1" or more

    Returns:
        The initialized CAN bus instance.
    """
    bus = can.Bus(channel = mycan, interface="socketcan")
    return bus

def vbus_init(name:str) -> tuple[can.BusABC, can.BusABC]:
    """Create a pair of virtual CAN buses sharing the same channel.

    Args:
        name: Name of the virtual channel both buses connect to.

    Returns:
        A tuple of (send bus, receive bus) on the shared virtual channel.
    """
    bus_send = can.Bus(interface="virtual", channel=name)
    bus_receive = can.Bus(interface="virtual", channel=name)
    return bus_send, bus_receive

def vbus_close(bus:can.BusABC) -> None:
    """Shut down a virtual CAN bus.

    Args:
        bus: The CAN bus instance to close.
    """
    bus.shutdown()
