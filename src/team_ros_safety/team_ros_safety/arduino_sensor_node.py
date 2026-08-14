import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Int32

from .packet_parser import PacketParser, ProtocolConst
from .sensor_data import parse_sensor_state
from .serial_connection import SerialConnection


class ArduinoSensorNode(Node):

    def __init__(self):
        super().__init__("arduino_sensor_node")

        self.declare_parameter("port", "/dev/tb3_sensor")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("read_period", 0.01)

        port = self.get_parameter("port").value
        baudrate = self.get_parameter("baudrate").value
        read_period = float(self.get_parameter("read_period").value)

        self.parser = PacketParser()
        self.tx_sequence = 0
        self.serial_connection = SerialConnection(port=port, baudrate=baudrate)

        self.button_pub = self.create_publisher(Bool, "/sensor/button", 10)
        self.flame_pub = self.create_publisher(Bool, "/sensor/flame", 10)
        self.temperature_pub = self.create_publisher(Float32, "/sensor/temperature", 10)
        self.humidity_pub = self.create_publisher(Float32, "/sensor/humidity", 10)
        self.led_state_pub = self.create_publisher(Int32, "/sensor/led_state", 10)

        self.create_subscription(Int32, "/cmd/led_color", self.led_command_callback, 10)
        self.create_timer(read_period, self.read_serial_callback)

        self.get_logger().info(
            f"Arduino sensor node started. port={port}, baudrate={baudrate}"
        )

    def read_serial_callback(self):
        try:
            data = self.serial_connection.read_available()
            if not data:
                return

            packets = self.parser.feed_data(data)
            for packet in packets:
                self.handle_packet(packet)

        except Exception as exc:
            self.get_logger().error(f"Serial read error: {exc}")

    def handle_packet(self, packet):
        if packet.packet_id == ProtocolConst.PKT_SENSOR_STATE:
            self.handle_sensor_state(packet.payload)

    def handle_sensor_state(self, payload):
        try:
            sensor = parse_sensor_state(payload)
        except ValueError as exc:
            self.get_logger().error(str(exc))
            return

        button_msg = Bool()
        button_msg.data = sensor.button
        self.button_pub.publish(button_msg)

        flame_msg = Bool()
        flame_msg.data = sensor.flame
        self.flame_pub.publish(flame_msg)

        temperature_msg = Float32()
        temperature_msg.data = float(sensor.temperature)
        self.temperature_pub.publish(temperature_msg)

        humidity_msg = Float32()
        humidity_msg.data = float(sensor.humidity)
        self.humidity_pub.publish(humidity_msg)

        led_msg = Int32()
        led_msg.data = int(sensor.led)
        self.led_state_pub.publish(led_msg)

    def led_command_callback(self, msg):
        led_state = int(msg.data)
        if led_state < 0 or led_state > 7:
            self.get_logger().warn(f"Invalid LED state: {led_state}")
            return

        packet = self.parser.build_packet_bytes(
            packet_id=ProtocolConst.PKT_SET_LED,
            payload=[led_state],
            sequence=self.tx_sequence,
        )
        self.tx_sequence = (self.tx_sequence + 1) & 0xFF
        self.serial_connection.write(packet)
        self.get_logger().info(f"LED command sent: {led_state}")

    def destroy_node(self):
        if hasattr(self, "serial_connection") and self.serial_connection and self.serial_connection.is_open:
            try:
                # Ctrl+C 종료 시 아두이노 LED 꺼짐(0: OFF) 패킷 전송
                packet = self.parser.build_packet_bytes(
                    packet_id=ProtocolConst.PKT_SET_LED,
                    payload=[0],  # 0: LED OFF
                    sequence=self.tx_sequence,
                )
                self.tx_sequence = (self.tx_sequence + 1) & 0xFF
                self.serial_connection.write(packet)
                self.serial_connection.flush()
                time.sleep(0.05)
                self.get_logger().info("노드 종료: 아두이노 LED 소등(OFF) 명령 전송 완료")
            except Exception as e:
                self.get_logger().error(f"종료 중 LED 소등 실패: {e}")

            self.serial_connection.close()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ArduinoSensorNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()



if __name__ == "__main__":
    main()
