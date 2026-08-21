"""
yolo_detector.py
team_ros_perception - YOLO Object & Fire Detector
======================================================================
[일반 개발자를 위한 비전 딥러닝 추론 및 보주 알고리즘 상세 설명 모듈]

이 클래스는 카메라 이미지에서 불꽃(Fire) 객체를 탐지하는 추론 엔진입니다.
딥러닝 모델(YOLOv8 ONNX)을 최우선으로 활용하며, 딥러닝 실패 시 OpenCV의 색상 기반(HSV)
알고리즘으로 안전하게 백업(Fallback) 작동하도록 이중화 설계되었습니다.

주요 처리 단계:
 1. 모델 로드: ONNXRuntime (1순위) -> OpenCV DNN (2순위) -> HSV 색상 탐지 (3순위)
 2. 전처리(Pre-processing): 카메라 이미지 -> 640x640 크기 변경 및 0~1 정규화
 3. 딥러닝 추론(Inference): YOLOv8 텐서 출력 계산 (8,400개 후보 영역)
 4. 후처리(Post-processing): 신뢰도(Confidence) 필터링 + NMS(중복 제거)
 5. HSV 보조 탐지: 주황/빨강 색상 영역 추출 및 가장 큰 불꽃 영역 산출
"""

import os
import cv2
import numpy as np
from pathlib import Path


class YoloDetector:
    """ONNXRuntime / OpenCV cv2.dnn 기반 ONNX YOLO 추론 엔진"""

    def __init__(self, model_path: str = None, conf_threshold: float = 0.25):
        """
        [생성자] 모델 경로 설정 및 추론 엔진 초기화
        :param model_path: ONNX 모델 파일 경로 (None일 경우 패키지 내 기본 파일 탐색)
        :param conf_threshold: 객체 탐지 최소 신뢰도 임계값 (기본값: 0.25 = 25%)
        """
        self.conf_threshold = conf_threshold
        self.ort_session = None
        self.input_name = None
        self.net = None
        self.using_onnx = False

        # ------------------------------------------------------------------
        # 1. 모델 파일(.onnx) 경로 자동 탐색
        # ------------------------------------------------------------------
        if model_path is None or not os.path.exists(model_path):
            share_fire_model = None
            try:
                # ROS 2 설치 디렉토리(share) 패키지 경로에서 모델 탐색
                from ament_index_python.packages import get_package_share_directory
                pkg_share = Path(get_package_share_directory("team_ros_perception"))
                share_fire_model = pkg_share / "models" / "fire_yolov8n.onnx"
            except Exception:
                pass

            # 파이썬 소스 코드 위치 기준 상대 경로 탐색
            script_dir = Path(__file__).resolve().parent
            candidate_paths = [
                share_fire_model,
                script_dir.parent / "models" / "fire_yolov8n.onnx",
            ]
            for candidate in candidate_paths:
                if candidate and candidate.exists():
                    model_path = str(candidate)
                    break

        # ------------------------------------------------------------------
        # 2. ONNX 추론 엔진 로드 (이중화)
        # ------------------------------------------------------------------
        if model_path and os.path.exists(model_path):
            # [1순위] ONNXRuntime 라이브러리 사용
            # - Ubuntu 22.04의 OpenCV 4.5.4 C++ 동적 텐서 버그를 회피하는 가장 안정적인 방법
            try:
                import onnxruntime as ort
                self.ort_session = ort.InferenceSession(model_path)
                self.input_name = self.ort_session.get_inputs()[0].name
                self.using_onnx = True
                print(f"[YoloDetector] ONNXRuntime 기반 딥러닝 모델 로드 성공: {model_path}")
            except Exception as e:
                # [2순위] ONNXRuntime 미설치 시 OpenCV DNN 모듈로 폴백
                try:
                    self.net = cv2.dnn.readNetFromONNX(model_path)
                    self.using_onnx = True
                    print(f"[YoloDetector] OpenCV cv2.dnn 기반 모델 로드 성공: {model_path}")
                except Exception as e_dnn:
                    print(f"[YoloDetector] ONNX 모델 로드 실패 (HSV 보조 모드 전환): {e_dnn}")
                    self.using_onnx = False

    def detect(self, frame: np.ndarray) -> tuple[bool, float, float, float, tuple, str]:
        """
        [메인 탐지 메소드] 입력 카메라 이미지에서 불꽃 탐지 수행
        :param frame: 카메라로부터 받은 OpenCV BGR 이미지 (Numpy 배열)
        :return: (탐지여부[bool], 중심좌표X[float], 중심좌표Y[float], 신뢰도[float], 경계상자(x1,y1,x2,y2), 라벨명[str])
        """
        if frame is None:
            return False, 0.0, 0.0, 0.0, (0, 0, 0, 0), ""

        # 딥러닝 ONNX 모델을 사용할 수 있으면 YOLO 추론 수행
        if self.using_onnx:
            try:
                return self._detect_onnx(frame)
            except Exception as e:
                print(f"[YoloDetector] ONNX 추론 지원 불가 (OpenCV C++ 텐서 이슈) -> HSV 보조 색상 탐지 모드로 고정 전환")
                self.using_onnx = False
                return self._detect_hsv_fallback(frame)
        else:
            # ONNX 모델이 없는 경우 OpenCV HSV 색상 기반 탐지 수행
            return self._detect_hsv_fallback(frame)

    def _detect_onnx(self, frame: np.ndarray) -> tuple[bool, float, float, float, tuple, str]:
        """
        [YOLOv8 ONNX 딥러닝 추론 및 후처리 단계]
        YOLOv8 모델은 입력 이미지에서 8,400개의 후보 영역(Candidate Boxes)을 출력합니다.
        이 함수는 이를 분석하여 진짜 불꽃 영역 1개를 최종 선별합니다.
        """
        h, w = frame.shape[:2]

        # ------------------------------------------------------------------
        # 1. 이미지 전처리 (Pre-processing)
        # ------------------------------------------------------------------
        # - 1/255.0 : 0~255 픽셀값을 0.0~1.0 사이 float 값으로 정규화
        # - (640, 640) : YOLO 모델 입력 크기로 리사이즈
        # - swapRB=True : OpenCV BGR 색상 채널을 YOLO 학습 채널인 RGB로 변경
        blob = cv2.dnn.blobFromImage(frame, 1 / 255.0, (640, 640), swapRB=True, crop=False)

        # ------------------------------------------------------------------
        # 2. 신경망 추론 (Forward Pass)
        # ------------------------------------------------------------------
        if self.ort_session is not None:
            # ONNXRuntime 실행
            outputs = self.ort_session.run(None, {self.input_name: blob})[0]
        elif self.net is not None:
            # OpenCV DNN 실행
            self.net.setInput(blob)
            outputs = self.net.forward()
        else:
            return self._detect_hsv_fallback(frame)

        # ------------------------------------------------------------------
        # 3. 텐서 모양(Shape) 변환
        # ------------------------------------------------------------------
        # YOLOv8 ONNX의 기본 출력 텐서 모양: (1, 6, 8400) 또는 (1, 84, 8400)
        # - 8400 : 화면 전체 격자(Grid)에서 예측한 후보 상자 개수
        # - 6 : [중심X, 중심Y, 너비, 높이, 클래스0확률, 클래스1확률]
        if len(outputs.shape) == 3:
            outputs = outputs[0]  # (6, 8400) 모양으로 차원 축소

        # (6, 8400) 행렬을 행/열 전치하여 (8400, 6)으로 변환 (8,400개 행을 한개씩 수월하게 순회하기 위함)
        if outputs.shape[0] < outputs.shape[1]:
            outputs = outputs.T

        boxes = []
        confidences = []
        class_ids = []

        # 640x640 모델 좌표를 원래 원본 카메라 해상도(W x H)로 되돌리기 위한 스케일 비율
        x_factor = w / 640.0
        y_factor = h / 640.0

        # ------------------------------------------------------------------
        # 4. 8,400개 후보 상자 검사 & 신뢰도 필터링
        # ------------------------------------------------------------------
        for row in outputs:
            classes_scores = row[4:]  # index 4 이후부터는 각 클래스(불꽃 등)일 확률 값
            max_score = np.max(classes_scores)

            # 설정한 최소 임계값(conf_threshold = 25%) 이상인 객체만 1차 선별
            if max_score >= self.conf_threshold:
                class_id = np.argmax(classes_scores)
                cx_raw, cy_raw, bw_raw, bh_raw = row[0:4]  # 640x640 공간 상의 중심좌표 및 너비/높이

                # 원본 카메라 해상도 크기로 좌표 복원 (Bounding Box 좌상단 x, y, 너비, 높이)
                left = int((cx_raw - bw_raw / 2.0) * x_factor)
                top = int((cy_raw - bh_raw / 2.0) * y_factor)
                width = int(bw_raw * x_factor)
                height = int(bh_raw * y_factor)

                boxes.append([left, top, width, height])
                confidences.append(float(max_score))
                class_ids.append(int(class_id))

        # 신뢰도를 통과한 후보 상자가 없으면 HSV 보조 탐지로 전환
        if not boxes:
            return self._detect_hsv_fallback(frame)

        # ------------------------------------------------------------------
        # 5. NMS (Non-Maximum Suppression) : 중복 겹침 상자 제거
        # ------------------------------------------------------------------
        # 동일한 불꽃 하나에 대해 수십 개의 상자가 겹쳐서 탐지될 때,
        # IoU(상자 겹침 비율) 45% 이상인 중복 상자들을 제거하고 가장 확신도가 높은 상자 1개만 선별
        indices = cv2.dnn.NMSBoxes(boxes, confidences, self.conf_threshold, 0.45)

        if len(indices) > 0:
            idx = indices[0]
            if isinstance(idx, (list, tuple, np.ndarray)):
                idx = idx[0]

            box = boxes[idx]
            conf = confidences[idx]
            cid = class_ids[idx]

            left, top, width, height = box
            center_x = left + width / 2.0  # 최종 불꽃의 중심 X 좌표 (카메라 프레임 기준)
            center_y = top + height / 2.0  # 최종 불꽃의 중심 Y 좌표 (카메라 프레임 기준)
            bbox = (max(0, left), max(0, top), min(w, left + width), min(h, top + height))
            label = "Fire" if cid == 0 else f"Object_{cid}"

            return True, center_x, center_y, conf, bbox, label

        return self._detect_hsv_fallback(frame)

    def _detect_hsv_fallback(self, frame: np.ndarray) -> tuple[bool, float, float, float, tuple, str]:
        """
        [OpenCV HSV 색상 기반 보조 불꽃 탐지기]
        ONNX 딥러닝 모델이 미작동하거나 탐지에 실패했을 때,
        화염의 대표적 색상 범위(주황/붉은색) 픽셀을 직접 추적하여 불꽃을 찾는 알고리즘입니다.
        """
        # 1. BGR 색상 공간을 조도에 강인한 HSV(Hue, Saturation, Value) 색상 공간으로 변환
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # 2. 불꽃의 HSV 색상 범위 정의
        # - Hue (색상): 0 ~ 40 (붉은색~주황색 영역)
        # - Saturation (채도): 120 ~ 255 (원색에 가까운 선명함)
        # - Value (명도): 150 ~ 255 (밝은 빛)
        lower_fire = np.array([0, 120, 150], dtype=np.uint8)
        upper_fire = np.array([40, 255, 255], dtype=np.uint8)

        # 3. 색상 마스크 생성 (해당 범위 픽셀은 흰색(255), 나머지는 검은색(0))
        mask = cv2.inRange(hsv, lower_fire, upper_fire)

        # 4. 모폴로지 연산 (Morphological Operations) : 노이즈 자잘한 점 제거 및 구멍 메우기
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)   # 열림: 자잘한 먼지 노이즈 제거
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)  # 닫힘: 화염 내부의 빈 구멍 메우기

        # 5. 흰색 덩어리(윤곽선/Contour) 추출
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return False, 0.0, 0.0, 0.0, (0, 0, 0, 0), ""

        # 6. 발견된 덩어리 중 가장 면적이 넓은 화염 덩어리 선별
        largest_contour = max(contours, key=cv2.contourArea)

        # 면적이 300 픽셀 미만인 작은 노이즈(조명 등)는 무시
        if cv2.contourArea(largest_contour) < 300.0:
            return False, 0.0, 0.0, 0.0, (0, 0, 0, 0), ""

        # 7. 가장 큰 화염 덩어리의 최소 외각 사각형 및 중심점 산출
        x, y, w_box, h_box = cv2.boundingRect(largest_contour)
        cx = float(x + w_box / 2.0)
        cy = float(y + h_box / 2.0)

        return True, cx, cy, 0.80, (x, y, x + w_box, y + h_box), "fire_hsv"
