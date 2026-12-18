clear; clc; close all;

%% 1. URDF 로봇 모델 불러오기
urdfFile = "robotic_arms.urdf";

assert(isfile(urdfFile), "현재 폴더에 robotic_arms.urdf 파일이 없습니다.");

robot = importrobot(urdfFile);
robot.DataFormat = "row";
robot.Gravity = [0 0 -9.81];

%% 2. tool_tip 추가
tool = rigidBody("tool_tip");
toolJoint = rigidBodyJoint("tool_tip_fixed", "fixed");

% 그리퍼 끝단 보정값
toolOffset = [0 -0.15 0];

setFixedTransform(toolJoint, trvec2tform(toolOffset));
tool.Joint = toolJoint;
addBody(robot, tool, "Link_7");

endEffector = "tool_tip";

%% 3. 관절 개수 확인
nJoint = 6;

%% 4. 관절 제한 범위 설정
% 서보모터 회전 범위 240도를 기준으로 -120도 ~ +120도 설정
jointMin = deg2rad([-120, -120, -120, -120, -120, -120]);
jointMax = deg2rad([ 120,  120,  120,  120,  120,  120]);

%% 5. 시작 자세 및 시작점 계산
qStart = homeConfiguration(robot);

Tstart = getTransform(robot, qStart, endEffector);
startPos = Tstart(1:3, 4);

disp("=== 시작점 tool_tip 위치 [m] ===");
disp(startPos');

disp("=== 시작점 tool_tip 위치 [mm] ===");
disp(startPos' * 1000);

%% 6. 랜덤 관절각 샘플링
nSample = 5000;

points = zeros(nSample, 3);

for i = 1:nSample
    q = jointMin + rand(1, nJoint) .* (jointMax - jointMin);

    T = getTransform(robot, q, endEffector);
    points(i, :) = T(1:3, 4)';
end

%% 7. 작업공간 시각화 + 로봇팔 모델 + 시작점 표시
figure;
ax = axes;
hold(ax, "on");

% 작업공간 점 표시
scatter3(ax, points(:,1), points(:,2), points(:,3), ...
    8, points(:,3), "filled");

% 가운데 로봇팔 형상 표시
show(robot, qStart, ...
    "Visuals", "on", ...
    "Frames", "off", ...
    "PreservePlot", true, ...
    "Parent", ax);

% 시작점 표시
plot3(ax, startPos(1), startPos(2), startPos(3), ...
    "go", "MarkerSize", 12, "LineWidth", 3);

% 시작점 라벨 표시
text(startPos(1), startPos(2), startPos(3), ...
    "  Start", ...
    "FontSize", 11, ...
    "FontWeight", "bold");

grid(ax, "on");
axis(ax, "equal");

xlabel(ax, "X [m]");
ylabel(ax, "Y [m]");
zlabel(ax, "Z [m]");
title(ax, "Robot Arm Reachable Workspace from Start Position");

colorbar;
view(ax, 3);

legend(ax, ...
    "Reachable Workspace", ...
    "Start Position", ...
    "Location", "best");

%% 8. 대략적인 작업 범위 출력
xRange = [min(points(:,1)), max(points(:,1))];
yRange = [min(points(:,2)), max(points(:,2))];
zRange = [min(points(:,3)), max(points(:,3))];

disp("=== 작업공간 대략 범위 [m] ===");
disp("X 범위:");
disp(xRange);

disp("Y 범위:");
disp(yRange);

disp("Z 범위:");
disp(zRange);

disp("=== 작업공간 대략 범위 [mm] ===");
disp("X 범위 [mm]:");
disp(xRange * 1000);

disp("Y 범위 [mm]:");
disp(yRange * 1000);

disp("Z 범위 [mm]:");
disp(zRange * 1000);

%% 9. 시작점 기준 이동 가능 범위 출력
xRelative = (xRange - startPos(1)) * 1000;
yRelative = (yRange - startPos(2)) * 1000;
zRelative = (zRange - startPos(3)) * 1000;

disp("=== 시작점 기준 이동 가능 범위 [mm] ===");
disp("X 방향 이동 가능 범위 [mm]:");
disp(xRelative);

disp("Y 방향 이동 가능 범위 [mm]:");
disp(yRelative);

disp("Z 방향 이동 가능 범위 [mm]:");
disp(zRelative);