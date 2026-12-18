import os
import time
import json
import math
import serial
import cv2
import numpy as np
import pyrealsense2 as rs
import ikpy.chain
from pydantic import BaseModel, Field
from google import genai
from google.genai import types

# ==========================================
# 1. New Gemini API 설정 및 스키마 정의
# ==========================================
API_KEY = os.environ["GEMINI_API_KEY"]
client = genai.Client(api_key=API_KEY)

class TargetObject(BaseModel):
    object_name: str = Field(description="인식된 물체의 이름 (예: 'apple', 'can')")
    pixel_x: int = Field(description="물체 중심의 이미지 가로 픽셀 좌표 (u)")
    pixel_y: int = Field(description="물체 중심의 이미지 세로 픽셀 좌표 (v)")
    priority: int = Field(description="집기 작업 우선순위 (낮을수록 먼저 처리)")

# ==========================================
# 2. 하드웨어 추상화 인터페이스 (로봇 팔 제어)
# ==========================================
class DualRobotArmController:
    def __init__(self):
        try:
            self.serial_port = serial.Serial(
                port='/dev/ttyUSB0', 
                baudrate=115200,
                timeout=0.5
            )
            print("로봇 팔 시리얼 포트 연결 성공.")
        except Exception as e:
            print(f"시리얼 연결 실패: {e}")
            self.serial_port = None

        try:
            self.left_arm_chain = ikpy.chain.Chain.from_urdf_file("so100_left.urdf")
            self.right_arm_chain = ikpy.chain.Chain.from_urdf_file("so100_right.urdf")
            print("역운동학(IK) 체인 모델 로드 완료.")
        except Exception as e:
            print(f"URDF 가동 모델 로드 실패: {e}")
            self.left_arm_chain = None
            self.right_arm_chain = None

        self.cam_to_robot = np.array([
            [1.0, 0.0, 0.0, 0.00],
            [0.0, 1.0, 0.0, -0.15],
            [0.0, 0.0, 1.0, 0.45],
            [0.0, 0.0, 0.0, 1.0]
        ])

        self.left_servo_ids = [1, 2, 3, 4, 5, 6]
        self.right_servo_ids = [11, 12, 13, 14, 15, 16]

    def allocate_arm(self, x_robot: float) -> str:
        return "left" if x_robot < 0 else "right"

    def calculate_ik(self, arm_side: str, target_pos: list) -> list:
        chain = self.left_arm_chain if arm_side == "left" else self.right_arm_chain
        if chain is None:
            return [0.0] * 6
        
        target_matrix = np.eye(4)
        target_matrix[:3, 3] = target_pos
        joint_angles = chain.inverse_kinematics(target_matrix)
        return joint_angles[1:7]

    def send_servo_command(self, servo_id: int, position: int, duration: int = 1000):
        if self.serial_port is None or not self.serial_port.is_open:
            return

        pos_h = (position >> 8) & 0xFF
        pos_l = position & 0xFF
        time_h = (duration >> 8) & 0xFF
        time_l = duration & 0xFF
        
        packet = [0xFF, 0xFF, servo_id, 0x07, 0x03, 0x2A, pos_l, pos_h, time_l, time_h]
        checksum = ~(sum(packet[2:]) & 0xFF) & 0xFF
        packet.append(checksum)
        
        self.serial_port.write(bytearray(packet))

    def execute_pick_and_place(self, arm_side: str, x: float, y: float, z: float):
        print(f"[{arm_side.upper()} ARM] 구동 시작 -> 목표 좌표 X:{x:.2f}, Y:{y:.2f}, Z:{z:.2f}")
        
        angles = self.calculate_ik(arm_side, [x, y, z])
        servo_ids = self.left_servo_ids if arm_side == "left" else self.right_servo_ids
        
        for i, angle in enumerate(angles):
            deg = math.degrees(angle)
            motor_step = int((deg + 180) * (4095 / 360))
            motor_step = max(0, min(4095, motor_step))
            self.send_servo_command(servo_ids[i], motor_step, duration=1500)
        
        time.sleep(1.5)
        
        gripper_id = servo_ids[-1]
        print(f"[{arm_side.upper()} ARM] 그리퍼 닫기")
        self.send_servo_command(gripper_id, 2600, duration=500)
        time.sleep(0.7)
        
        box_coordinate = [-0.15, 0.25, 0.20] if arm_side == "left" else [0.15, 0.25, 0.20]
        box_angles = self.calculate_ik(arm_side, box_coordinate)
        
        for i, angle in enumerate(box_angles):
            deg = math.degrees(angle)
            motor_step = int((deg + 180) * (4095 / 360))
            self.send_servo_command(servo_ids[i], max(0, min(4095, motor_step)), duration=1500)
            
        time.sleep(1.5)
        
        print(f"[{arm_side.upper()} ARM] 상자 적재 및 그리퍼 개방")
        self.send_servo_command(gripper_id, 1400, duration=500)
        time.sleep(0.5)


# ==========================================
# 3. 메인 파이프라인 구동
# ==========================================
def main():
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

    profile = pipeline.start(config)
    align_to = rs.stream.color
    align = rs.align(align_to)

    color_stream = profile.get_stream(rs.stream.color)
    intrinsics = color_stream.as_video_stream_profile().get_intrinsics()

    arm_controller = DualRobotArmController()

    try:
        print("시스템 대기 중... 3초 후 인식을 시작합니다.")
        time.sleep(3)

        frames = pipeline.wait_for_frames()
        aligned_frames = align.process(frames)
        color_frame = aligned_frames.get_color_frame()
        depth_frame = aligned_frames.get_depth_frame()

        if not color_frame or not depth_frame:
            print("카메라 프레임 획득 실패")
            return

        color_image = np.asanyarray(color_frame.get_data())
        
        _, encoded_img = cv2.imencode('.jpg', color_image)
        image_bytes = encoded_img.tobytes()

        image_part = types.Part.from_bytes(data=image_bytes, mime_type="image/jpeg")
        prompt = "이미지 내에서 상자에 담아야 할 대상 물체를 하나 찾아내어 정교한 중심부 2D 픽셀 좌표를 반환하라."
        
        print("Gemini API 물체 인식 요청 중 (Robotics-ER)...")
        
        response = client.models.generate_content(
            model='gemini-robotics-er-1.6-preview',
            contents=[prompt, image_part],
            config=types.GenerateContentConfig(
                response_mime_type="application/json",
                response_schema=TargetObject,
            ),
        )
        
        result = json.loads(response.text)
        u = result['pixel_x']
        v = result['pixel_y']
        obj_name = result['object_name']
        print(f"인식 성공: [{obj_name}] 픽셀 좌표 -> u: {u}, v: {v}")

        depth_in_meters = depth_frame.get_distance(u, v)
        if depth_in_meters == 0:
            print("경고: 유효한 뎁스 값을 읽을 수 없습니다. 주변 영역 샘플링 시도.")
            for dx in range(-2, 3):
                for dy in range(-2, 3):
                    depth_in_meters = depth_frame.get_distance(u + dx, v + dy)
                    if depth_in_meters > 0: break
                if depth_in_meters > 0: break

        camera_coordinate = rs.rs2_deproject_pixel_to_point(intrinsics, [u, v], depth_in_meters)
        X_c, Y_c, Z_c = camera_coordinate
        print(f"카메라 기준 3D 좌표 -> X: {X_c:.3f}m, Y: {Y_c:.3f}m, Z: {Z_c:.3f}m")

        pos_homo = np.array([X_c, Y_c, Z_c, 1.0])
        robot_coordinate = arm_controller.cam_to_robot.dot(pos_homo)
        X_r, Y_r, Z_r = robot_coordinate[0], robot_coordinate[1], robot_coordinate[2]

        target_arm = arm_controller.allocate_arm(X_r)
        print(f"태스크 할당 결정: {target_arm} 로봇 팔 구동")
        
        arm_controller.execute_pick_and_place(target_arm, X_r, Y_r, Z_r)

    finally:
        pipeline.stop()
        print("시스템 정상 종료.")

if __name__ == "__main__":
    main()
