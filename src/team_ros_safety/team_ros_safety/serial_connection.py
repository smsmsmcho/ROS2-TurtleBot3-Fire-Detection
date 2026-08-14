try:
    import serial
except ImportError:  # pragma: no cover - target robot dependency
    serial = None


class SerialConnection:
    def __init__(self, port: str, baudrate: int, timeout: float = 0.0):
        if serial is None:
            raise RuntimeError(
                "pyserial is required. Install the ROS package 'python3-serial'."
            )

        self._serial = serial.Serial(
            port=port,
            baudrate=int(baudrate),
            timeout=float(timeout),
        )

    def read_available(self) -> bytes:
        waiting = self._serial.in_waiting
        if waiting <= 0:
            return b""
        return self._serial.read(waiting)

    def write(self, packet: bytes):
        self._serial.write(bytes(packet))

    @property
    def is_open(self) -> bool:
        return self._serial is not None and self._serial.is_open

    def flush(self):
        if self._serial and self._serial.is_open:
            self._serial.flush()

    def close(self):
        if self._serial and self._serial.is_open:
            self._serial.close()

