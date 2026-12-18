clear; clc; close all;

%% 1. URDF 불러오기
urdfFile = "robotic_arms.urdf";

assert(isfile(urdfFile), "현재 폴더에 robotic_arms.urdf 파일이 없습니다.");

robot = importrobot(urdfFile);
robot.DataFormat = "row";
robot.Gravity = [0 0 -9.81];

%% 2. 엔드이펙터 설정
endEffector = "Link_7";

%% 3. 초기 관절각 설정
q0 = homeConfiguration(robot);

%% 4. 현재 엔드이펙터 위치 확인
T0 = getTransform(robot, q0, endEffector);
currentPos = T0(1:3, 4);

disp("현재 엔드이펙터 위치 [m]:");
disp(currentPos');

%% 5. 목표 위치 설정
% 단위는 m
% 예시: 현재 위치에서 X +20mm, Z -20mm 이동
targetPos = currentPos + [0.01; 0; -0.015];

% 직접 좌표를 넣고 싶으면 위 줄 대신 아래처럼 사용
% targetPos = [0.020; 0.040; 0.380];

disp("목표 엔드이펙터 위치 [m]:");
disp(targetPos');

%% 6. 목표 변환행렬 생성
Ttarget = T0;
Ttarget(1:3, 4) = targetPos;

%% 7. IK Solver 생성
ik = inverseKinematics("RigidBodyTree", robot);

% 위치만 중요하게 계산
% 앞 3개 = 자세 방향 가중치
% 뒤 3개 = 위치 가중치
weights = [0 0 0 1 1 1];

initialGuess = q0;

%% 8. 역기구학 계산
[qSol, solInfo] = ik(endEffector, Ttarget, weights, initialGuess);

%% 9. 결과 출력
disp("IK 계산 결과 qSol [rad]:");
disp(qSol);

disp("IK 계산 결과 qSol [deg]:");
disp(rad2deg(qSol));

disp("IK solver 상태:");
disp(solInfo.Status);

disp("IK 상세 정보:");
disp(solInfo);

%% 10. 계산 결과 검증
Tsol = getTransform(robot, qSol, endEffector);
actualPos = Tsol(1:3, 4);

posError = norm(targetPos - actualPos);

disp("실제 도달 위치 [m]:");
disp(actualPos');

disp("목표 위치와 실제 위치 오차 [m]:");
disp(posError);

disp("목표 위치 [m] / 실제 위치 [m] 비교:");
disp(table(targetPos, actualPos, ...
    'VariableNames', {'TargetPosition_m', 'ActualPosition_m'}, ...
    'RowNames', {'X','Y','Z'}));

%% 11. 로봇 자세 시각화
figure;
show(robot, q0, "Visuals", "on", "Frames", "off");
title("Initial Pose");
axis equal;
view(3);
grid on;

figure;
show(robot, qSol, "Visuals", "on", "Frames", "off");
title("IK Result Pose");
axis equal;
view(3);
grid on;