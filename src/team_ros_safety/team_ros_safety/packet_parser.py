from dataclasses import dataclass
from typing import List, Optional


class ProtocolConst:
    START_BYTE = 0xAA
    END_BYTE_1 = 0xAA
    END_BYTE_2 = 0xEE

    PKT_SENSOR_STATE = 0x31
    PKT_SET_LED = 0x41
    PKT_PING = 0x7F

    MAX_PAYLOAD_LEN = 32


class ParserState:
    WAIT_START_1 = 0
    WAIT_START_2 = 1
    WAIT_START_3 = 2
    READ_PACKET_ID = 3
    READ_LENGTH = 4
    READ_SEQUENCE = 5
    READ_PAYLOAD = 6
    READ_CHECKSUM = 7
    READ_END_1 = 8
    READ_END_2 = 9


@dataclass
class PacketData:
    packet_id: int
    length: int
    sequence: int
    payload: List[int]


class PacketParser:
    def __init__(self):
        self.reset_parser()

    def reset_parser(self):
        self._state = ParserState.WAIT_START_1
        self._rx_packet_id = 0
        self._rx_length = 0
        self._rx_sequence = 0
        self._rx_payload: List[int] = []
        self._rx_checksum = 0

    def calc_checksum(
        self,
        packet_id: int,
        length: int,
        sequence: int,
        payload: List[int],
    ) -> int:
        return (packet_id + length + sequence + sum(payload)) & 0xFF

    def build_packet_bytes(
        self,
        packet_id: int,
        payload: List[int],
        sequence: int,
    ) -> bytearray:
        length = len(payload)
        checksum = self.calc_checksum(packet_id, length, sequence, payload)

        packet = bytearray(
            [
                ProtocolConst.START_BYTE,
                ProtocolConst.START_BYTE,
                ProtocolConst.START_BYTE,
                packet_id & 0xFF,
                length & 0xFF,
                sequence & 0xFF,
            ]
        )
        packet.extend([byte & 0xFF for byte in payload])
        packet.extend([checksum, ProtocolConst.END_BYTE_1, ProtocolConst.END_BYTE_2])
        return packet

    def feed_data(self, data: bytes) -> List[PacketData]:
        completed_packets = []
        for byte_in in data:
            packet = self._parse_byte(byte_in & 0xFF)
            if packet:
                completed_packets.append(packet)
        return completed_packets

    def _parse_byte(self, byte_in: int) -> Optional[PacketData]:
        if self._state == ParserState.WAIT_START_1:
            if byte_in == ProtocolConst.START_BYTE:
                self._state = ParserState.WAIT_START_2

        elif self._state == ParserState.WAIT_START_2:
            if byte_in == ProtocolConst.START_BYTE:
                self._state = ParserState.WAIT_START_3
            else:
                self.reset_parser()

        elif self._state == ParserState.WAIT_START_3:
            if byte_in == ProtocolConst.START_BYTE:
                self._state = ParserState.READ_PACKET_ID
            else:
                self.reset_parser()

        elif self._state == ParserState.READ_PACKET_ID:
            self._rx_packet_id = byte_in
            self._state = ParserState.READ_LENGTH

        elif self._state == ParserState.READ_LENGTH:
            self._rx_length = byte_in
            if self._rx_length > ProtocolConst.MAX_PAYLOAD_LEN:
                self.reset_parser()
                return None
            self._rx_payload = []
            self._state = ParserState.READ_SEQUENCE

        elif self._state == ParserState.READ_SEQUENCE:
            self._rx_sequence = byte_in
            if self._rx_length == 0:
                self._state = ParserState.READ_CHECKSUM
            else:
                self._state = ParserState.READ_PAYLOAD

        elif self._state == ParserState.READ_PAYLOAD:
            self._rx_payload.append(byte_in)
            if len(self._rx_payload) >= self._rx_length:
                self._state = ParserState.READ_CHECKSUM

        elif self._state == ParserState.READ_CHECKSUM:
            self._rx_checksum = byte_in
            self._state = ParserState.READ_END_1

        elif self._state == ParserState.READ_END_1:
            if byte_in == ProtocolConst.END_BYTE_1:
                self._state = ParserState.READ_END_2
            else:
                self.reset_parser()

        elif self._state == ParserState.READ_END_2:
            if byte_in == ProtocolConst.END_BYTE_2:
                calculated = self.calc_checksum(
                    self._rx_packet_id,
                    self._rx_length,
                    self._rx_sequence,
                    self._rx_payload,
                )
                if calculated == self._rx_checksum:
                    valid_packet = PacketData(
                        self._rx_packet_id,
                        self._rx_length,
                        self._rx_sequence,
                        self._rx_payload,
                    )
                    self.reset_parser()
                    return valid_packet

            self.reset_parser()

        else:
            self.reset_parser()

        return None
