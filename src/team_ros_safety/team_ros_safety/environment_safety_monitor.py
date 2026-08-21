import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Int32, String
from std_srvs.srv import Trigger
from sensor_msgs.msg import BatteryState



class EnvironmentSafetyMonitor(Node):
    def __init__(self):
        super().__init__("environment_safety_monitor")

        self.declare_parameter("temperature_warning_c", 45.0)
        self.declare_parameter("temperature_critical_c", 60.0)
        self.declare_parameter("humidity_low_percent", 20.0)
        self.declare_parameter("humidity_high_percent", 80.0)
        self.declare_parameter("battery_warning_percent", 35.0)
        self.declare_parameter("sensor_timeout_sec", 5.0)
        self.declare_parameter("publish_period", 0.5)
        self.declare_parameter("led_republish_sec", 1.0)
        self.declare_parameter("button_triggers_alert", True)
        self.declare_parameter("publish_normal_state", True)
        self.declare_parameter("normal_led_code", 1)
        self.declare_parameter("warning_led_code", 6)
        self.declare_parameter("danger_led_code", 5)

        self.temperature = None
        self.camera_fire_detected = False
        self.humidity = None
        self.flame_detected = False
        self.button_pressed = False
        self.battery_percentage = None
        self.last_temp_time = None
        self.last_humidity_time = None
        self.last_flame_time = None
        self.last_alert_key = None
        self.last_led_publish_time = None
        self.flame_count = 0
        self.flame_threshold = 5 


        self.create_subscription(Bool, "/sensor/flame", self._on_flame, 10)
        self.create_subscription(Bool, "/sensor/button", self._on_button, 10)
        self.create_subscription(Float32, "/sensor/temperature", self._on_temperature, 10)
        self.create_subscription(Float32, "/sensor/humidity", self._on_humidity, 10)
        self.create_subscription(Bool,"/fire_detected",self._on_camera_fire,10)
        self.create_subscription(BatteryState,"/battery_state",self._on_battery,10)

        self.stop_patrol_client = self.create_client(Trigger, "/stop_patrol")
        self.emergency_stop_client = self.create_client(Trigger,"/emergency_stop")

        self.hmi_pub = self.create_publisher(String, "/hmi/command", 10)
        self.led_pub = self.create_publisher(String, "/actuator/led", 10)
        self.arduino_led_pub = self.create_publisher(Int32, "/cmd/led_color", 10)
        self.status_pub = self.create_publisher(String, "/safety/environment_status", 10)

        publish_period = float(self.get_parameter("publish_period").value)
        self.create_timer(publish_period, self._evaluate)

        self.get_logger().info("Environment safety monitor started.")

    def _mark_sensor_seen(self):
        self.last_sensor_time = self.get_clock().now()

    def _on_camera_fire(self, msg):
        self.camera_fire_detected = bool(msg.data)
        

    def _on_flame(self, msg):
        self.flame_detected = bool(msg.data)
        if self.flame_detected:
            self.flame_count += 1
        else:
            self.flame_count = 0
        self.last_flame_time = self.get_clock().now()

    def _on_button(self, msg):
        self.button_pressed = bool(msg.data)
        self._mark_sensor_seen()

    def _on_temperature(self, msg):
        self.temperature = float(msg.data)
        self.last_temp_time = self.get_clock().now()

    def _on_humidity(self, msg):
        self.humidity = float(msg.data)
        self.last_humidity_time = self.get_clock().now()

    
    def _on_battery(self, msg):
        # sensor_msgs/BatteryState.percentage
        self.battery_percentage = float(msg.percentage)

    def _evaluate(self):

        alert = self._compute_alert()
        if alert is None:
            return

        key, hmi_command, led_color, led_code, detail = alert
        now = self.get_clock().now()
        state_changed = key != self.last_alert_key

        if state_changed:
            self._publish_string(self.hmi_pub, hmi_command)
            self._publish_string(self.status_pub, detail)
            if key == "NORMAL":
                self.get_logger().info(detail)
            if key =="BUTTON_ALERT":
                req = Trigger.Request()
                self.emergency_stop_client.call_async(req)
            if key =="FIRE":
                self._request_stop_patrol()

            else:
                self.get_logger().warn(detail)

        if state_changed or self._should_republish_led(now):
            self._publish_string(self.led_pub, led_color)
            led_msg = Int32()
            led_msg.data = int(led_code)
            self.arduino_led_pub.publish(led_msg)
            self.last_led_publish_time = now

        self.last_alert_key = key

    def _should_republish_led(self, now) -> bool:
        if self.last_led_publish_time is None:
            return True

        led_republish_sec = float(self.get_parameter("led_republish_sec").value)
        elapsed = (now - self.last_led_publish_time).nanoseconds / 1_000_000_000
        return elapsed >= led_republish_sec

    def _compute_alert(self):
        if self.last_sensor_time is None:
            return None

        sensor_timeout_sec = float(self.get_parameter("sensor_timeout_sec").value)
        warning_led_code = int(self.get_parameter("warning_led_code").value)
        danger_led_code = int(self.get_parameter("danger_led_code").value)
        normal_led_code = int(self.get_parameter("normal_led_code").value)
        now = self.get_clock().now()

        if self.last_temp_time is None:
            sensor_timeout = True
        elif (now - self.last_temp_time).nanoseconds / 1_000_000_000 > sensor_timeout_sec:
            sensor_timeout = True

        if self.last_humidity_time is None:
            sensor_timeout = True
        elif (now - self.last_humidity_time).nanoseconds / 1_000_000_000 > sensor_timeout_sec:
            sensor_timeout = True

        if self.last_flame_time is None:
            sensor_timeout = True
        elif (now - self.last_flame_time).nanoseconds / 1_000_000_000 > sensor_timeout_sec:
            sensor_timeout = True

        if sensor_timeout:
            return (
                "SENSOR_TIMEOUT",
                "SENSOR_TIMEOUT",
                "YELLOW_BLINK",
                warning_led_code,
                "Sensor data timeout",
            )
        if self.camera_fire_detected or self.flame_count >= self.flame_threshold:
            return (
                "FIRE",
                "FIRE",
                "RED_BLINK",
                danger_led_code,
                "Flame detected: emergency LED warning enabled",
            )

        if bool(self.get_parameter("button_triggers_alert").value) and self.button_pressed:
   
            return (
                "BUTTON_ALERT",
                "EMERGENCY",
                "RED_BLINK",
                danger_led_code,
                "Push button pressed: emergency LED warning enabled",
            )

        temperature_warning_c = float(self.get_parameter("temperature_warning_c").value)
        temperature_critical_c = float(self.get_parameter("temperature_critical_c").value)
        if self.temperature is not None and self.temperature >= temperature_critical_c:
            return (
                "TEMP_CRITICAL",
                "TEMP_CRITICAL",
                "RED_BLINK",
                danger_led_code,
                f"Critical temperature: {self.temperature:.1f}C",
            )

        if self.temperature is not None and self.temperature >= temperature_warning_c:
            return (
                "TEMP_HIGH",
                "TEMP_HIGH",
                "YELLOW_BLINK",
                warning_led_code,
                f"High temperature warning: {self.temperature:.1f}C",
            )

        humidity_low_percent = float(self.get_parameter("humidity_low_percent").value)
        humidity_high_percent = float(self.get_parameter("humidity_high_percent").value)

        if (self.humidity or 0.0) >= humidity_high_percent:

            return (
                "HUMIDITY_HIGH",
                "HUMIDITY_HIGH",
                "YELLOW_BLINK",
                warning_led_code,
                f"High humidity warning: {self.humidity:.1f}%",
            )

        if 0.0 < (self.humidity or 0.0) <= humidity_low_percent:
            return (
                "HUMIDITY_LOW",
                "HUMIDITY_LOW",
                "YELLOW_BLINK",
                warning_led_code,
                f"Low humidity warning: {self.humidity:.1f}%",
            )

        
        if self.battery_percentage is not None:

            battery_warning_percent = float(
                self.get_parameter(
                    "battery_warning_percent"
                ).value
            )

            if (
                self.battery_percentage
                <= battery_warning_percent
            ):

                return (
                    "BATTERY_LOW",
                    "BATTERY_LOW",
                    "YELLOW_BLINK",
                    warning_led_code,
                    (
                        f"Low battery warning: "
                        f"{self.battery_percentage:.0f}%"
                    ),
                )


        if not bool(self.get_parameter("publish_normal_state").value):
            return None

        return (
            "NORMAL",
            "NORMAL",
            "BLUE_ON",
            normal_led_code,
            self._normal_status_text(),
        )

    def _normal_status_text(self) -> str:
        temp = "unknown" if self.temperature is None else f"{self.temperature:.1f}C"
        humidity = "unknown" if self.humidity is None else f"{self.humidity:.1f}%"
        battery = ("unknown"if self.battery_percentage is None else f"{self.battery_percentage:.0f}%")
        return f"Environment normal: temperature={temp}, humidity={humidity} battery={battery}"


    def _request_stop_patrol(self):
        if not self.stop_patrol_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error("/stop_patrol 서비스를 찾을 수 없습니다.")
            return

        req = Trigger.Request()
        future = self.stop_patrol_client.call_async(req)
        future.add_done_callback(self._stop_patrol_response)

    def _stop_patrol_response(self, future):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info("순찰을 정지합니다.")
            else:
                self.get_logger().warn(response.message)
        except Exception as e:
            self.get_logger().error(f"/stop_patrol 호출 실패: {e}")

    

    @staticmethod
    def _publish_string(publisher, value: str):
        msg = String()
        msg.data = value
        publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = EnvironmentSafetyMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
