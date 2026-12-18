# 원격조작 학습 검증 기록
원격조작 20회, 4,375프레임에 대한 개발 당시의 분석 자료입니다.
- `servo_only_mlp_result.txt`: 양팔 서보 관절각 기반 기준 MLP의 검증 결과
- `phase_split/phase_split_summary.json`: 동작 단계별 분리 모델 검증 결과
- `subphase_split/`: 일곱 세부 동작 모델의 원본 NPZ와 검증 요약

동작별 검증 샘플 수로 가중 평균한 MAE는 phase split 2.8059°, subphase split 2.5142°입니다. 실제 파지 성공률이나 양팔 자율 협업 성공률을 의미하지 않습니다. 원본 데이터셋과 학습 환경 전체는 공개본에 포함하지 않았습니다.
