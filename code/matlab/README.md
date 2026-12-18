# 기구학 및 토크 분석
`inverse_kinematic_solver.m`, `kinematic.m`, `torque.m`은 프로젝트에서 사용한 SO-101 URDF 기반 분석 코드입니다. `initial/`에는 초기 로봇 모델에 대한 워크스페이스 및 위치 IK 검토가 있습니다.

실행 시 Robotics System Toolbox, 원본 URDF가 참조하는 메시, 작업 폴더 설정이 필요합니다. 토크 분석의 `projectDir`은 당시 MATLAB Drive 경로이므로 환경에 맞게 조정해야 합니다. 모델/메시 전체는 재배포하지 않았습니다. 분석 결과 CSV는 [results/torque](../../results/torque)에 보존했습니다.
