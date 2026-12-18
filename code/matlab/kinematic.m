clear; clc; close all;

urdfFile = "so101_new_calib.urdf";

robot = importrobot(urdfFile);
robot.DataFormat = "row";
robot.Gravity = [0 0 -9.81];

q = homeConfiguration(robot);

%% URDF에서 joint-parent-child 정보 직접 읽기
txt = fileread(urdfFile);

jointBlocks = regexp(txt, '<joint[\s\S]*?</joint>', 'match');

parentLinks = {};
childLinks = {};
jointNames = {};
jointTypes = {};

for i = 1:numel(jointBlocks)
    block = jointBlocks{i};

    nameToken = regexp(block, '<joint\s+name="([^"]+)"\s+type="([^"]+)"', 'tokens');
    parentToken = regexp(block, '<parent\s+link="([^"]+)"', 'tokens');
    childToken = regexp(block, '<child\s+link="([^"]+)"', 'tokens');

    if ~isempty(nameToken) && ~isempty(parentToken) && ~isempty(childToken)
        jointNames{end+1} = nameToken{1}{1};
        jointTypes{end+1} = nameToken{1}{2};
        parentLinks{end+1} = parentToken{1}{1};
        childLinks{end+1} = childToken{1}{1};
    end
end

%% 각 link의 위치 얻기
bodyNames = robot.BodyNames;

linkPos = containers.Map;

% base는 원점으로 설정
linkPos(robot.BaseName) = [0 0 0];

for i = 1:numel(bodyNames)
    name = bodyNames{i};

    try
        T = getTransform(robot, q, name);
        linkPos(name) = T(1:3,4)';
    catch
        % 변환을 못 얻는 링크는 건너뜀
    end
end

%% Figure 1: 조인트/링크 구조만 표시
figure('Name','SO-101 Joint Structure Only');
hold on; grid on; axis equal;
title("SO-101 Joint / Link Structure");
xlabel("X [m]"); ylabel("Y [m]"); zlabel("Z [m]");
view(135,20);

for i = 1:numel(parentLinks)
    pName = parentLinks{i};
    cName = childLinks{i};

    if isKey(linkPos, pName) && isKey(linkPos, cName)
        p = linkPos(pName);
        c = linkPos(cName);

        plot3([p(1), c(1)], [p(2), c(2)], [p(3), c(3)], ...
            'k-', 'LineWidth', 2);

        plot3(c(1), c(2), c(3), 'ro', ...
            'MarkerSize', 6, 'LineWidth', 1.5);
    end
end

plot3(0,0,0,'bs','MarkerSize',8,'LineWidth',2);
text(0,0,0,"  base",'FontSize',8);

hold off;

%% Figure 2: STL 외형 모델만 표시
figure('Name','SO-101 Visual Model Only');

show(robot, q, ...
    "Visuals", "on", ...
    "Collisions", "off", ...
    "Frames", "off");

axis equal;
grid on;
view(135,20);
title("SO-101 Visual Model");
xlabel("X [m]"); ylabel("Y [m]"); zlabel("Z [m]");

%% Figure 3: 외형 모델 + 조인트 구조 같이 표시
figure('Name','Joint/link Structure');

ax = axes;
show(robot, q, ...
    "Visuals", "on", ...
    "Collisions", "off", ...
    "Frames", "off", ...
    "Parent", ax);

hold(ax, 'on');
grid(ax, 'on');
axis(ax, 'equal');
view(ax, 135, 20);

title("Joint/link Structure");
xlabel("X [m]"); ylabel("Y [m]"); zlabel("Z [m]");

%% 1) 모델을 살짝 투명하게 만들기
p = findobj(ax, 'Type', 'Patch');
for k = 1:numel(p)
    p(k).FaceAlpha = 0.3;   % 0.3~0.6 사이에서 조절
    p(k).EdgeAlpha = 0.05;
end

%% 2) 현재 카메라 방향 쪽으로 구조를 살짝 띄우기
camDir = campos(ax) - camtarget(ax);
camDir = camDir / norm(camDir);

offsetDist = 0.006;   % 6 mm 정도, 필요하면 0.003~0.01로 조절
offset = offsetDist * camDir;

%% 3) 조인트 구조 그리기
for i = 1:numel(parentLinks)
    pName = parentLinks{i};
    cName = childLinks{i};

    if isKey(linkPos, pName) && isKey(linkPos, cName)
        p0 = linkPos(pName) + offset;
        c0 = linkPos(cName) + offset;

        % 선
        plot3(ax, [p0(1), c0(1)], ...
                  [p0(2), c0(2)], ...
                  [p0(3), c0(3)], ...
                  'k-', 'LineWidth', 2.5);

        % 점
        scatter3(ax, c0(1), c0(2), c0(3), ...
            70, 'r', 'filled', ...
            'MarkerEdgeColor', 'w', ...
            'LineWidth', 1.2);
    end
end

% base 점도 표시
base0 = [0 0 0] + offset;
scatter3(ax, base0(1), base0(2), base0(3), ...
    70, 'r', 'filled', ...
    'MarkerEdgeColor', 'w', ...
    'LineWidth', 1.2);

hold(ax, 'off');

%% 확인용 출력
disp("불러온 링크 이름:");
disp(robot.BodyNames');

disp("URDF에서 읽은 조인트 연결:");
for i = 1:numel(parentLinks)
    fprintf("%s : %s -> %s\n", jointNames{i}, parentLinks{i}, childLinks{i});
end