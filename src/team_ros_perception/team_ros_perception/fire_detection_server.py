import os
import time
from datetime import datetime
from std_msgs.msg import Bool

import cv2
import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from team_ros_interfaces.srv import DetectFire


class FireDetectionServer(Node):

    def __init__(self):
        super().__init__('fire_detection_server')

        # ==========================================================
        # Parameters
        # ==========================================================

        self.declare_parameter(
            'image_topic',
            '/image_raw'
        )

        self.declare_parameter(
            'save_directory',
            '/home/csm/ros_main_project_01/fire_images'
        )

        # 불꽃으로 판단할 최소 contour 면적
        self.declare_parameter(
            'min_fire_area',
            500.0
        )

        # 불꽃 사진 저장 후 다시 저장하기까지 대기 시간
        self.declare_parameter(
            'fire_save_interval',
            5.0
        )

        # ==========================================================
        # Parameter values
        # ==========================================================

        self.image_topic = self.get_parameter(
            'image_topic'
        ).value

        self.save_directory = os.path.expanduser(
            self.get_parameter(
                'save_directory'
            ).value
        )

        self.min_fire_area = float(
            self.get_parameter(
                'min_fire_area'
            ).value
        )

        self.fire_save_interval = float(
            self.get_parameter(
                'fire_save_interval'
            ).value
        )

        # ==========================================================
        # State
        # ==========================================================

        # PatrolManager가 enable=true를 보내야 True
        self.detecting = False

        # 마지막으로 불꽃 사진을 저장한 시간
        self.last_fire_save_time = None

        # 가장 최근 카메라 프레임
        self.latest_frame = None

        #같은 불꽃 감지여부 확인
        self.fire_event_handled = False

        # ==========================================================
        # OpenCV
        # ==========================================================

        self.bridge = CvBridge()

        # ==========================================================
        # Camera subscriber & publisher
        # ==========================================================

        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            10
        )

        self.fire_detected_pub = self.create_publisher(Bool,'/fire_detected',10)

        # ==========================================================
        # Service server
        # ==========================================================

        self.fire_service = self.create_service(
            DetectFire,
            '/detect_fire',
            self.detect_fire_service_callback
        )

        # ==========================================================
        # Save directory
        # ==========================================================

        try:
            os.makedirs(
                self.save_directory,
                exist_ok=True
            )

        except OSError as e:

            self.get_logger().error(
                f'Failed to create image directory: '
                f'{self.save_directory}'
            )

            self.get_logger().error(
                str(e)
            )

        # ==========================================================
        # Startup log
        # ==========================================================

        self.get_logger().info(
            '=========================================='
        )

        self.get_logger().info(
            'Fire Detection Server Started'
        )

        self.get_logger().info(
            f'Image topic        : {self.image_topic}'
        )

        self.get_logger().info(
            f'Save directory     : {self.save_directory}'
        )

        self.get_logger().info(
            f'Min fire area      : {self.min_fire_area}'
        )

        self.get_logger().info(
            f'Cooldown            : '
            f'{self.fire_save_interval:.1f} sec'
        )

        self.get_logger().info(
            'Service            : /detect_fire'
        )

        self.get_logger().info(
            'Detection status   : DISABLED'
        )

        self.get_logger().info(
            '=========================================='
        )

    # ==============================================================
    # Camera callback
    # ==============================================================

    def image_callback(self, msg):

        try:

            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

        except Exception as e:

            self.get_logger().error(
                f'Failed to convert camera image: {e}'
            )

            return

        # 최신 프레임 저장
        self.latest_frame = frame

        # 감지가 꺼져 있으면 여기서 끝
        if not self.detecting:
            return

        # ----------------------------------------------------------
        # OpenCV fire detection
        # ----------------------------------------------------------

        fire_detected, fire_contour = self.detect_fire(
            frame
        )

        if not fire_detected:
            return

        # 이미 처리한 화재라면 무시
        if self.fire_event_handled:
            return

        # ----------------------------------------------------------
        # Fire detected
        # ----------------------------------------------------------

        self.handle_fire_detection(
            frame,
            fire_contour
        )

    # ==============================================================
    # Service callback
    # ==============================================================

    def detect_fire_service_callback(
        self,
        request,
        response
    ):

        # ==========================================================
        # START
        # ==========================================================

        if request.enable:

            self.detecting = True
            self.fire_event_handled = False
            # 새로운 감지 세션이 시작되므로
            # 이전 cooldown은 초기화
            self.last_fire_save_time = None

            msg = Bool()
            msg.data = False
            self.fire_detected_pub.publish(msg)


            response.success = True
            response.detecting = True
            response.message = (
                'Fire detection started'
            )

            self.get_logger().info(
                '🔥 Fire detection STARTED'
            )

        # ==========================================================
        # STOP
        # ==========================================================

        else:

            self.detecting = False

            response.success = True
            response.detecting = False
            response.message = (
                'Fire detection stopped'
            )

            self.get_logger().info(
                '🛑 Fire detection STOPPED'
            )

        return response

    # ==============================================================
    # Fire detection
    # ==============================================================

    def detect_fire(self, frame):

        # ----------------------------------------------------------
        # BGR → HSV
        # ----------------------------------------------------------

        hsv = cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2HSV
        )

        # ----------------------------------------------------------
        # Flame color range
        #
        # H : 0 ~ 40
        # S : 120 ~ 255
        # V : 150 ~ 255
        #
        # 빨강 / 주황 / 노랑 계열
        # ----------------------------------------------------------

        lower_fire = np.array(
            [0, 120, 150],
            dtype=np.uint8
        )

        upper_fire = np.array(
            [40, 255, 255],
            dtype=np.uint8
        )

        mask = cv2.inRange(
            hsv,
            lower_fire,
            upper_fire
        )

        # ----------------------------------------------------------
        # Noise removal
        # ----------------------------------------------------------

        kernel = np.ones(
            (5, 5),
            np.uint8
        )

        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_OPEN,
            kernel
        )

        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_CLOSE,
            kernel
        )

        # ----------------------------------------------------------
        # Find contours
        # ----------------------------------------------------------

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        if not contours:

            return False, None

        # 가장 큰 영역
        largest_contour = max(
            contours,
            key=cv2.contourArea
        )

        max_area = cv2.contourArea(
            largest_contour
        )

        # ----------------------------------------------------------
        # Minimum area check
        # ----------------------------------------------------------

        if max_area < self.min_fire_area:

            return False, None

        return True, largest_contour

    # ==============================================================
    # Fire handling
    # ==============================================================

    def handle_fire_detection(
        self,
        frame,
        contour
    ):

        current_time = time.monotonic()

        # ----------------------------------------------------------
        # Cooldown check
        # ----------------------------------------------------------

        if self.last_fire_save_time is not None:

            elapsed = (
                current_time -
                self.last_fire_save_time
            )

            if elapsed < self.fire_save_interval:

                return

        # ----------------------------------------------------------
        # Fire confirmed
        # ----------------------------------------------------------

        area = cv2.contourArea(
            contour
        )

        self.get_logger().warn(
            '🔥🔥 FIRE DETECTED! '
            f'area={area:.1f}'
        )

        # ----------------------------------------------------------
        # Draw detection result
        # ----------------------------------------------------------

        result_frame = frame.copy()

        x, y, w, h = cv2.boundingRect(
            contour
        )

        cv2.rectangle(
            result_frame,
            (x, y),
            (x + w, y + h),
            (0, 255, 0),
            2
        )

        cv2.putText(
            result_frame,
            'FIRE DETECTED',
            (x, max(y - 10, 30)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 255, 0),
            2
        )

        # ----------------------------------------------------------
        # Save image
        # ----------------------------------------------------------

        image_path = self.save_fire_image(
            result_frame
        )

        if image_path:

            self.fire_event_handled = True
            # 저장 성공했을 때만 cooldown 시작
            self.last_fire_save_time = current_time

            msg = Bool()
            msg.data = True
            self.fire_detected_pub.publish(msg)

            self.get_logger().warn(
                f'🔥 Fire image saved: {image_path}'
            )

            self.get_logger().info(
                f'Next fire image can be saved '
                f'in {self.fire_save_interval:.1f} sec'
            )

    # ==============================================================
    # Save fire image
    # ==============================================================

    def save_fire_image(self, frame):

        timestamp = datetime.now().strftime(
            '%Y%m%d_%H%M%S_%f'
        )

        filename = (
            f'fire_{timestamp}.jpg'
        )

        image_path = os.path.join(
            self.save_directory,
            filename
        )

        try:

            success = cv2.imwrite(
                image_path,
                frame
            )

        except Exception as e:

            self.get_logger().error(
                f'Exception while saving image: {e}'
            )

            return None

        if not success:

            self.get_logger().error(
                f'Failed to save image: {image_path}'
            )

            return None

        return image_path


def main(args=None):

    rclpy.init(args=args)

    node = FireDetectionServer()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        node.get_logger().info(
            'Fire Detection Server shutting down'
        )

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':
    main()

