clear; clc; close all;

%% 1. URDF 불러오기
urdfFile = "so101_new_calib.urdf";

assert(isfile(urdfFile), "현재 폴더에 so101_new_calib.urdf 파일이 없습니다.");

robot = importrobot(urdfFile);
robot.DataFormat = "row";
robot.Gravity = [0 0 -9.81];

%% 2. 엔드이펙터 설정
endEffector = "gripper_frame_link";

%% 3. 초기 관절각 설정
q0 = homeConfiguration(robot);

%% 4. 현재 엔드이펙터 위치 확인
T0 = getTransform(robot, q0, endEffector);
currentPos = T0(1:3, 4);

disp("현재 엔드이펙터 위치 [m]:");
disp(currentPos');

%% 5. 목표 위치 설정
% 처음에는 무조건 작은 이동부터 테스트
targetPos = currentPos + [0.01; 0; -0.015];

disp("목표 엔드이펙터 위치 [m]:");
disp(targetPos');

%% 6. 목표 변환행렬 생성
Ttarget = T0;
Ttarget(1:3, 4) = targetPos;

%% 7. IK Solver 생성
ik = inverseKinematics("RigidBodyTree", robot);

% 위치만 중요하게 계산
weights = [0 0 0 1 1 1];

initialGuess = q0;

%% 8. 역기구학 계산
[qSol, solInfo] = ik(endEffector, Ttarget, weights, initialGuess);

%% 9. 결과 출력
disp("IK 계산 결과 qSol [rad]:");
disp(qSol);

disp("IK 계산 결과 qSol [deg]:");
qSolDeg = rad2deg(qSol);
disp(qSolDeg);

disp("IK solver 상태:");
disp(solInfo.Status);

%% 10. 계산 결과 검증
Tsol = getTransform(robot, qSol, endEffector);
actualPos = Tsol(1:3, 4);

posError = norm(targetPos - actualPos);

disp("실제 도달 위치 [m]:");
disp(actualPos');

disp("목표 위치와 실제 위치 오차 [m]:");
disp(posError);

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

%% 12. Unity용 IK 결과 JSON 저장

% qSol을 degree로 변환
qSolDeg = rad2deg(qSol);

% 움직이는 관절 이름 추출
jointNames = strings(1, 0);

for i = 1:numel(robot.Bodies)
    j = robot.Bodies{i}.Joint;
    if j.Type ~= "fixed"
        jointNames(end+1) = string(j.Name);
    end
end

% Unity로 보낼 구조체 생성
out = struct();

out.source = "MATLAB_SO101_IK";
out.urdf = urdfFile;
out.end_effector = endEffector;
out.unit = "degree";

out.joint_names = jointNames;
out.joint_deg = qSolDeg;

out.target_position_m = targetPos';
out.actual_position_m = actualPos';
out.position_error_m = posError;

out.ik_status = string(solInfo.Status);

% JSON 저장
jsonText = jsonencode(out, "PrettyPrint", true);

outputFile = "unity_so101_ik_result.json";

fid = fopen(outputFile, "w");
fprintf(fid, "%s", jsonText);
fclose(fid);

disp("Unity용 IK 결과 JSON 저장 완료:");
disp(outputFile);