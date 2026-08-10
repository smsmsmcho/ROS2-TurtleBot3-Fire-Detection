import time
import cv2
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtCore import Qt

class VisualHandler:
    def __init__(self, ui):
        self.ui = ui
        
        self.last_image_time = time.time()
        self.camera_error_reported = False

    def update_camera_frame(self, cv_image):
        self.last_image_time = time.time()
        
        if self.camera_error_reported:
            self.camera_error_reported = False
            self.ui.lbl_camera.setStyleSheet("background-color: #1e1e1e; color: white; font-size: 20px; font-weight: bold;")

        try:
            frame = cv_image
            # 만약 카메라가 상하 반전되어 들어온다면 아래 코드를 유지하고, 정방향이면 주석처리하세요.
            frame = cv2.flip(frame, 0) 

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