import os
import time
import json
import cv2
import numpy as np
import pyrealsense2 as rs
import google.generativeai as genai
from pydantic import BaseModel, Field

# ==========================================
# 1. Gemini API 설정 및 스키마 정의
# ==========================================
genai.configure(api_key=os.environ["GEMINI_API_KEY"])

class TargetObject(BaseModel):
    object_name: str = Field(description="인식된 물체의 이름 (예: 'apple', 'can')")
    pixel_x: int = Field(description="물체 중심의 이미지 가로 픽셀 좌표 (u)")
    pixel_y: int = Field(description="물체 중심의 이미지 세로 픽셀 좌표 (v)")
    priority: int = Field(description="집기 작업 우선순위 (낮을수록 먼저 처리)")

# Gemini 모델 세팅 (속도가 빠른 1.5 Flash 사용)
model = genai.GenerativeModel(
    model_name="gemini-1.5-flash",
    generation_config={
        "response_mime_type": "application/json",
        "response_schema": TargetObject,
    }
)

# ==========================================
# 2. 하드웨어 추상화 인터페이스 (로봇 팔 제어)
# ==========================================
class DualRobotArmController:
    def __init__(self):
        # 각 로봇 팔과의 시리얼 통신 초기화 코드가 기입되는 곳입니다.
        print("듀얼 로봇 팔 제어 시스템 초기화 완료.")
        # 카메라 좌표계 -> 로봇 좌표계 변환 행렬 (캘리브레이션 값)
        self.cam_to_robot = np.array([
            [1, 0, 0, 0.0],  # X축 변환
            [0, 1, 0, -0.2], # Y축 변환 (카메라가 로봇 뒤에 있을 경우 등)
            [0, 0, 1, 0.5],  # Z축 변환
            [0, 0, 0, 1]
        ])
        
    def execute_pick_and_place(self, arm_side: str, x: float, y: float, z: float):
        """
        입력받은 3D 좌표 기준 역운동학(IK)을 계산하여 서보모터를 구동하는 함수
        """
        print(f"[{arm_side.upper()} ARM] Target 3D Coord -> X: {x:.3f}, Y: {y:.3f}, Z: {z:.3f} 이동 중...")
        # 역운동학 계산 후 모터 패킷 전송 (의사 코드 생략)
        time.sleep(2)
        print(f"[{arm_side.upper()} ARM] 박스에 적재 완료.")

    def allocate_arm(self, x_robot: float):
        """좌우 영역에 기반하여 태스크를 분배"""
        if x_robot < 0:
            return "left"
        else:
            return "right"

# ==========================================
# 3. 메인 파이프라인 구동
# ==========================================
def main():
    # RealSense 파이프라인 초기화
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

    profile = pipeline.start(config)
    align_to = rs.stream.color
    align = rs.align(align_to)

    # 내재 매트릭스(Intrinsic) 획득
    color_stream = profile.get_stream(rs.stream.color)
    intrinsics = color_stream.as_video_stream_profile().get_intrinsics()

    arm_controller = DualRobotArmController()

    try:
        print("시스템 대기 중... 3초 후 인식을 시작합니다.")
        time.sleep(3)

        # 1. 프레임 캡처 및 정렬
        frames = pipeline.wait_for_frames()
        aligned_frames = align.process(frames)
        color_frame = aligned_frames.get_color_frame()
        depth_frame = aligned_frames.get_depth_frame()

        if not color_frame or not depth_frame:
            print("카메라 프레임 획득 실패")
            return

        # 이미지 포맷 변환 (OpenCV -> RGB)
        color_image = np.asanyarray(color_frame.get_data())
        rgb_image = cv2.cvtColor(color_image, cv2.COLOR_BGR2RGB)
        
        # 이미지 압축 (API 송신 최적화)
        _, encoded_img = cv2.imencode('.jpg', color_image)
        image_bytes = encoded_img.tobytes()

        # 2. Gemini API를 이용한 물체 분석 요청
        prompt = (
            "너는 로봇 제어 시스템의 비전 모듈이다. "
            "이미지 내에서 상자에 담아야 할 대상 물체를 하나 찾아내어 정교한 중심부 2D 픽셀 좌표를 반환하라."
        )
        
        print("Gemini API 물체 인식 요청 중...")
        response = model.generate_content([
            prompt,
            {"mime_type": "image/jpeg", "data": image_bytes}
        ])
        
        # 3. 데이터 파싱
        result = json.loads(response.text)
        u = result['pixel_x']
        v = result['pixel_y']
        obj_name = result['object_name']
        print(f"인식 성공: [{obj_name}] 픽셀 좌표 -> u: {u}, v: {v}")

        # 4. 뎁스 추출 및 3D 역투영 변환
        # RealSense의 픽셀 타겟 공간 내부의 뎁스 거리값 측정 (미터 단위)
        depth_in_meters = depth_frame.get_distance(u, v)
        if depth_in_meters == 0:
            print("경고: 유효한 뎁스 값을 읽을 수 없습니다. 주변 영역 샘플링을 시도합니다.")
            # 주변 5x5 이웃 픽셀에서 유효값 탐색
            for dx in range(-2, 3):
                for dy in range(-2, 3):
                    depth_in_meters = depth_frame.get_distance(u + dx, v + dy)
                    if depth_in_meters > 0: break
                if depth_in_meters > 0: break

        # RealSense 내장 함수를 통한 3D 카메라 좌표 변환
        camera_coordinate = rs.rs2_deproject_pixel_to_point(intrinsics, [u, v], depth_in_meters)
        X_c, Y_c, Z_c = camera_coordinate
        print(f"카메라 기준 3D 좌표 -> X: {X_c:.3f}m, Y: {Y_c:.3f}m, Z: {Z_c:.3f}m")

        # 5. 카메라 좌표계를 로봇 월드 좌표계로 매핑
        # (기하학적 배치에 맞춰 선형 변환 처리 수행)
        pos_homo = np.array([X_c, Y_c, Z_c, 1.0])
        robot_coordinate = arm_controller.cam_to_robot.dot(pos_homo)
        X_r, Y_r, Z_r = robot_coordinate[0], robot_coordinate[1], robot_coordinate[2]

        # 6. 태스크 분배 및 실행
        target_arm = arm_controller.allocate_arm(X_r)
        print(f"태스크 할당 결정: {target_arm} 로봇 팔 구동")
        
        # 제어 명령 전달 (박스 좌표는 사전에 고정된 위치 값으로 전달)
        arm_controller.execute_pick_and_place(target_arm, X_r, Y_r, Z_r)

    finally:
        pipeline.stop()
        print("시스템 정상 종료.")

if __name__ == "__main__":
    main()
