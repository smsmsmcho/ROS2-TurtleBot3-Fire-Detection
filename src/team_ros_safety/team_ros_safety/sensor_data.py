from dataclasses import dataclass
from typing import List


@dataclass
class SensorState:
    button: bool
    flame: bool
    led: int
    temperature: float
    humidity: float


def _decode_int16(low_byte: int, high_byte: int) -> int:
    value = (low_byte & 0xFF) | ((high_byte & 0xFF) << 8)
    if value >= 32768:
        value -= 65536
    return value


def parse_sensor_state(payload: List[int]) -> SensorState:
    if len(payload) != 7:
        raise ValueError(f"Invalid sensor payload length: {len(payload)}")

    temperature_raw = _decode_int16(payload[3], payload[4])
    humidity_raw = _decode_int16(payload[5], payload[6])

    return SensorState(
        button=payload[0] != 0,
        flame=payload[1] != 0,
        led=int(payload[2]),
        temperature=temperature_raw / 100.0,
        humidity=humidity_raw / 100.0,
    )
