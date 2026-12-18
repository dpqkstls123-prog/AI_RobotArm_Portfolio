# AI 비전 및 실물 제어
`run_vision_ikpy_nostep_grasp.py`는 카메라와 Gemini 인식, ROI 깊이 선별, 경험적 위치 보정, IKPy 및 서보 제어를 연결한 실제 시험 코드입니다. 필요한 카메라·서보·보조 함수는 `run_subphase_policy_test.py`에서 가져옵니다.

프로젝트 기록용으로 원본 코드를 보존했으며, 실행 전 OpenNI2 SDK와 `OPENNI2_REDIST`, Gemini API 설정, 장비 포트 및 URDF/메시 위치, 서보 기준각과 제한값을 확인해야 합니다. 실물 동작 명령은 검증된 장비에서만 사용해야 합니다. 세부 동작별 모델 기록은 [results/learning/subphase_split](../../results/learning/subphase_split)에 있습니다. `early_prototypes/`에는 최종 Astra 구성 이전의 RealSense 기반 API 시험 코드가 있습니다. 해당 파일의 API 키는 환경변수로 대체했습니다.
