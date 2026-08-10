import time
import cv2
import cv2.aruco as aruco
import numpy as np

from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtCore import Qt

class VisualHandler:
    def __init__(self, ui, marker_size, dictionary_name):
        self.ui = ui
        self.marker_size = marker_size
        
        self.last_image_time = time.time()
        self.camera_error_reported = False

        self.aruco_dict = aruco.Dictionary_get(aruco.DICT_4X4_50)
        self.aruco_params = aruco.DetectorParameters_create()

    def detect_aruco(self, frame):
        # --- 아루코 마커 인식 로직 주석 처리 ---
        # gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        # 
        # corners, ids, rejected = aruco.detectMarkers(
        #     gray, 
        #     self.aruco_dict, 
        #     parameters=self.aruco_params
        # )
        # 
        # if ids is not None:
        #     aruco.drawDetectedMarkers(frame, corners, ids)
        # 
        #     for i, marker_id in enumerate(ids.flatten()):
        #         marker_corners = corners[i][0]
        #         
        #         center_x = float(np.mean(marker_corners[:, 0]))
        #         center_y = float(np.mean(marker_corners[:, 1]))
        #             
        #         pixel_width_1 = np.linalg.norm(marker_corners[0] - marker_corners[1])
        #         pixel_width_2 = np.linalg.norm(marker_corners[2] - marker_corners[3])
        #         pixel_width = float((pixel_width_1 + pixel_width_2) / 2.0)
        #             
        #         cv2.circle(frame, (int(center_x), int(center_y)), 5, (0, 0, 255), -1)
        #             
        #         info_text = f"ID: {marker_id} / W: {int(pixel_width)}px"
        #         cv2.putText(frame, info_text, (int(center_x) - 50, int(center_y) - 15), 
        #                     cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        # ---------------------------------------
            
        return frame

    def update_camera_frame(self, cv_image):
        self.last_image_time = time.time()
        
        if self.camera_error_reported:
            self.camera_error_reported = False
            self.ui.lbl_camera.setStyleSheet("background-color: #1e1e1e; color: white; font-size: 20px; font-weight: bold;")

        try:
            frame = cv_image
            frame = cv2.flip(frame, 0)

            # frame = self.detect_aruco(frame)

            frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            height, width, channel = frame_rgb.shape
            bytes_per_line = width * channel
            
            qt_img = QImage(frame_rgb.data, width, height, bytes_per_line, QImage.Format_RGB888)
            pixmap = QPixmap.fromImage(qt_img)
            
            scaled_pixmap = pixmap.scaled(self.ui.lbl_camera.width(), self.ui.lbl_camera.height(), Qt.KeepAspectRatio)
            self.ui.lbl_camera.setPixmap(scaled_pixmap)

        except Exception as e:
            print(f"Image Conversion Error: {e}")

    def check_camera_timeout(self):
        if time.time() - self.last_image_time > 3.0:
            if not self.camera_error_reported:
                self.ui.lbl_camera.setText("카메라 신호 끊김 (3초 경과)\n- 카메라 이상 감지 -")
                self.ui.lbl_camera.setStyleSheet("background-color: #1e1e1e; color: red; font-size: 20px; font-weight: bold;")
                self.camera_error_reported = True
                return True
        return False