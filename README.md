# AI 비전 기반 교육용 지능형 로봇팔

원광대학교 전자융합공학과 캡스톤디자인 프로젝트 | 2026.03.09 ~ 2026.06.20 | 4인 팀 · 팀장 채성주

**[프로젝트 영상 사이트](https://dpqkstls123-prog.github.io/AI_RobotArm_Portfolio/index.html)** · **[최종 자율 Pick & Place](https://dpqkstls123-prog.github.io/AI_RobotArm_Portfolio/index.html#auto-pnp)**

![오른팔 자율 Pick & Place 실물 시연](media/p/arm06_auto_pnp_a.jpg)

## 프로젝트 개요

카메라로 목표 물체를 선택하고 깊이 정보를 이용해 로봇 기준 좌표로 변환한 후, 역기구학을 통해 실물 로봇팔로 파지 및 이동을 수행하는 시스템입니다.

- 전체 제작비: 약 80만 원
- 최종 구현: 오른팔 1대의 큐브 자율 Pick & Place 및 왼팔 리더암 원격조작
- 수상: 2026 캡스톤디자인 경진대회 공학 부문 우수상 (2026.11.26, 원광대학교 앵커사업단)
- 양팔 동시 자율 협업과 충돌 방지는 미완성으로 후속 과제로 남겼습니다.

### 시스템 구성

```text
Astra RGB-D
  → Gemini Robotics 목표 물체 및 목표점
  → ROI 깊이 선별
  → 기준점 기반 경험적 좌표 보정
  → IKPy 역기구학
  → UART 버스 서보(STS3215)
  → 실제 오른팔 Pick & Place
```

Raspberry Pi 5에서 영상·깊이 처리 및 제어 명령을 실행했습니다. 정식 hand-eye 캘리브레이션 대신 실제 기준 물체와 보정 계수를 사용했습니다.

## 프로젝트에서 수행한 업무

팀장으로서 기획, 일정 및 예산 관리, 기구학 검토, 하드웨어 조립·보정, AI 비전과 제어 시스템 연동, Unity Robotics 양팔 작업공간 구성, 발표 및 보고서를 담당했습니다. 코드는 AI 코딩 도구의 도움을 받아 개발하고 실물 시험을 통해 수정·검증했습니다.

GA·PSO 기반 시뮬레이션 최적화는 팀원 담당 영역이며, 이 저장소는 그 코드 전체를 개인 성과로 공개하지 않습니다.

## 자료 구성

| 폴더 | 내용 |
|---|---|
| [code/vision](code/vision) | Gemini Robotics 목표점, ROI 깊이 계산, 경험적 좌표 보정, IKPy, 서보 구동 및 시험 코드 |
| [code/teleop](code/teleop) | 리더암–작업팔 원격조작, 관절각 읽기, 데이터 수집 및 서보 시험 |
| [code/matlab](code/matlab) | URDF 기구학·역기구학 검토, 관절별 토크 분석 및 초기 설계 검토 |
| [code/unity_workspace](code/unity_workspace) | URDF 계층 바인딩 및 작업공간 구성 관련 소스 발췌 |
| [results/torque](results/torque) | MATLAB에서 산출한 토크·질량·관절 정보 CSV |
| [results/vision](results/vision) | 목표점 인식, 깊이, 보정 좌표, IK 결과의 시험 로그 JSON |
| [results/learning](results/learning) | 원격조작 기록 기반 검증 결과와 세부 동작별 NumPy MLP 모델 |
| [media](media) | 동작 영상 7개, 썸네일 7개, 실물 제작 사진 2개 |
| [index.html](index.html) | 공개용 영상 사이트 |

### 핵심 소스 및 포트폴리오 대응

| 파일 | 설명 | 포트폴리오 주제 |
|---|---|---|
| [torque.m](code/matlab/torque.m) | 무작위 자세, 부하 조건별 요구 토크 계산 | 기구학·토크 분석 |
| [inverse_kinematic_solver.m](code/matlab/inverse_kinematic_solver.m) | SO-101 URDF 기반 역기구학 검토 | 기구학·토크 분석 |
| [run_vision_ikpy_nostep_grasp.py](code/vision/run_vision_ikpy_nostep_grasp.py) | 카메라 인식에서 IK·서보 제어·상자 이동까지 통합한 시험 코드 | AI 비전 / 비전·제어 연동 / 결과 |
| [run_subphase_policy_test.py](code/vision/run_subphase_policy_test.py) | Gemini 목표점 획득·원격조작 데이터 기반 단계별 정책 시험 및 보조 함수 | 시뮬레이션·데이터 / AI 비전 |
| [teleop_axes_relative_fast_dual.py](code/teleop/teleop_axes_relative_fast_dual.py) | 리더암 관절각 변화량을 작업팔에 반영 | 로봇팔 제어 |
| [record_teleop_fast_dual.py](code/teleop/record_teleop_fast_dual.py) | RGB·깊이·양팔 관절각 기록 | 시뮬레이션·데이터 |
| [So101UrdfSceneBinder.cs](code/unity_workspace/So101UrdfSceneBinder.cs) | Unity URDF 계층의 관절·링크 연결 | Unity 작업공간 구성 |
| [So101WorkspaceAutoCubeManagerLite.cs](code/unity_workspace/So101WorkspaceAutoCubeManagerLite.cs) | 작업공간의 큐브 배치 관련 구성 요소 | Unity 작업공간 구성 |

### 실험 및 검증 기록

- **MATLAB 토크:** [부하별 요구 토크 CSV](results/torque/SO101_payload_torque_result.csv). 모델 계산 및 안전율 1.5 적용 결과이며, 실제 파지 가능 중량의 실측 결과가 아닙니다.
- **비전·IK:** [시험 로그](results/vision). 목표점, 깊이, 경험적 보정, IK 좌표 및 서보 각도를 기록했습니다. 시연의 전체 성공률을 나타내는 데이터가 아닙니다.
- **원격조작 학습:** 20회, 4,375프레임. [서보 입력 기준 모델](results/learning/servo_only_mlp_result.txt)의 검증 MAE는 2.3813°, [세부 동작별 분리 모델](results/learning/subphase_split/subphase_split_summary.json)의 검증 샘플 가중 평균 MAE는 2.5142°입니다. 해당 지표는 다음 관절각 예측 오차이며 실제 파지 성공률과 구분합니다.

### 실물 사진

| 전원 및 배선 | 평행 그리퍼 |
|---|---|
| ![SMPS 및 서보 전원 배선](media/photos/power-wiring.jpg) | ![교체한 평행 그리퍼](media/photos/parallel-gripper.jpg) |

## 개발 환경 및 공개 범위

Python, OpenCV, NumPy, IKPy, Google Gemini API, OpenNI2, PySerial, MATLAB Robotics System Toolbox, Unity Robotics를 사용했습니다.

이 저장소는 취업 포트폴리오의 근거 자료로 선별한 **개발 당시의 소스·시험 기록**입니다. 바로 실행되는 완전한 배포 프로젝트는 아닙니다. 실제 구동에 필요한 장비, SDK, 카메라 설정, 모델 메시, 별도의 데이터셋 및 Unity 프로젝트 의존성은 포함하지 않았습니다. 실물 서보 동작은 각 장비의 ID·기준각·안전범위를 확인한 후에만 시험해야 합니다. 초기 API 시험 코드는 `code/vision/early_prototypes`로 구분했습니다.

- Gemini API 키는 공개용 복사본에서 제거하고 `GEMINI_API_KEY` 환경변수 참조로 변경했습니다.
- URDF의 비공개 CAD 문서 링크는 제외했습니다. SO-101 및 Robonine 평행 그리퍼는 외부 설계를 활용했으며, 해당 설계 전체를 독자 제작물로 주장하지 않습니다. SDK와 외부 라이브러리의 소스·메시 전체는 재배포하지 않습니다.
- 팀원 개인 연구노트, 원본 데이터 세트, 빌드 캐시, 전체 Unity 프로젝트 및 발표자료 원본은 포함하지 않았습니다.
- 모델·CSV·로그는 원본 결과값을 보존했습니다. 실험 코드는 환경 경로와 장비 설정을 조정해야 하며, 이 공개본에서 하드웨어 재실행은 수행하지 않았습니다.
