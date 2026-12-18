%% SO-101 완전 통합본
% 기능:
% 1) URDF 불러오기
% 2) URDF에서 joint-parent-child 정보 추출
% 3) 조인트 위치 계산
% 4) 외형 + 링크 구조 + L0~L3 + 관절 이름 Figure 생성
% 5) joint / mass 정보 표 생성
% 6) 기본 자세 중력 토크 계산
% 7) 랜덤 자세 최대 중력 토크 계산
% 8) 100g / 200g / 300g payload 조건 계산

clear; clc; close all;

%% ===================== 0. 작업 폴더 설정 =====================
projectDir = '/MATLAB Drive/New_robot_arms';
cd(projectDir);

urdfFile = fullfile(projectDir, 'so101_new_calib.urdf');

if ~isfile(urdfFile)
    error('so101_new_calib.urdf 파일을 찾을 수 없습니다. projectDir 경로와 파일명을 확인하세요.');
end

imageDir = 'ppt_images';
tableDir = 'analysis_tables';

if ~exist(imageDir, 'dir')
    mkdir(imageDir);
end

if ~exist(tableDir, 'dir')
    mkdir(tableDir);
end

%% ===================== 1. 사용자 설정 =====================
Nsample = 2000;                  % 랜덤 자세 샘플 수
payloadMasses = [0, 0.1, 0.2, 0.3];  % kg
safetyFactor = 1.5;

% payload 부착 링크 이름
% 비워두면 마지막 링크에 자동 부착
endEffectorName = '';

% payload가 엔드이펙터 프레임에서 얼마나 떨어져 있는지
payloadOffsetFromEE = [0 0 0];

%% ===================== 2. URDF 모델 불러오기 =====================
robot = importrobot(urdfFile);
robot.DataFormat = 'row';
robot.Gravity = [0 0 -9.81];

q = homeConfiguration(robot);

disp('=== SO-101 모델 불러오기 완료 ===');
disp(robot);
disp(' ');
disp('=== Body Names ===');
disp(robot.BodyNames');

%% ===================== 3. URDF 파일에서 joint-parent-child 정보 추출 =====================
txt = fileread(urdfFile);
jointBlocks = regexp(txt, '<joint[\s\S]*?</joint>', 'match');

jointNamesFromURDF = {};
jointTypesFromURDF = {};
parentLinks = {};
childLinks = {};

for i = 1:numel(jointBlocks)
    block = jointBlocks{i};

    nameToken = regexp(block, '<joint[^>]*name="([^"]+)"', 'tokens');
    typeToken = regexp(block, '<joint[^>]*type="([^"]+)"', 'tokens');
    parentToken = regexp(block, '<parent\s+link="([^"]+)"', 'tokens');
    childToken = regexp(block, '<child\s+link="([^"]+)"', 'tokens');

    if ~isempty(nameToken) && ~isempty(typeToken) && ~isempty(parentToken) && ~isempty(childToken)
        jointNamesFromURDF{end+1,1} = nameToken{1}{1};
        jointTypesFromURDF{end+1,1} = typeToken{1}{1};
        parentLinks{end+1,1} = parentToken{1}{1};
        childLinks{end+1,1} = childToken{1}{1};
    end
end

disp(' ');
disp('=== URDF에서 읽은 joint 연결 ===');
for i = 1:numel(jointNamesFromURDF)
    fprintf('%s : %s -> %s\n', jointNamesFromURDF{i}, parentLinks{i}, childLinks{i});
end

%% ===================== 4. 링크 위치 계산 =====================
% base link 찾기
uniqueParents = unique(parentLinks, 'stable');
uniqueChildren = unique(childLinks, 'stable');
rootCandidates = setdiff(uniqueParents, uniqueChildren, 'stable');

if ~isempty(rootCandidates)
    baseName = rootCandidates{1};
else
    baseName = 'base_link';
end

linkPos = containers.Map('KeyType', 'char', 'ValueType', 'any');
linkPos(baseName) = [0 0 0];

for i = 1:numel(robot.BodyNames)
    bodyName = robot.BodyNames{i};
    try
        T = getTransform(robot, q, bodyName);
        linkPos(bodyName) = T(1:3,4)';
    catch
    end
end

%% ===================== 5. Figure 1: 모델 + 링크 구조 + L0~L3 + 관절라벨 =====================
fig1 = figure('Name','Joint/link Structure');
clf;

ax1 = axes;

show(robot, q, ...
    'Visuals', 'on', ...
    'Collisions', 'off', ...
    'Frames', 'off', ...
    'Parent', ax1);

hold(ax1, 'on');
grid(ax1, 'on');
axis(ax1, 'equal');
view(ax1, 135, 20);

title(ax1, 'Joint/link Structure');
xlabel(ax1, 'X [m]');
ylabel(ax1, 'Y [m]');
zlabel(ax1, 'Z [m]');

% 모델 투명도
p = findobj(ax1, 'Type', 'Patch');
for k = 1:numel(p)
    p(k).FaceAlpha = 0.35;
    p(k).EdgeAlpha = 0.03;
end

% 주요 joint 위치
p_baseYaw       = localGetJointPos('shoulder_pan',   jointNamesFromURDF, childLinks, linkPos);
p_shoulderPitch = localGetJointPos('shoulder_lift',  jointNamesFromURDF, childLinks, linkPos);
p_elbowPitch    = localGetJointPos('elbow_flex',     jointNamesFromURDF, childLinks, linkPos);
p_wristPitch    = localGetJointPos('wrist_flex',     jointNamesFromURDF, childLinks, linkPos);
p_wristRoll     = localGetJointPos('wrist_roll',     jointNamesFromURDF, childLinks, linkPos);
p_gripperDrive  = localGetJointPos('gripper',        jointNamesFromURDF, childLinks, linkPos);

try
    p_gripperTip = localGetJointPos('gripper_frame_joint', jointNamesFromURDF, childLinks, linkPos);
catch
    p_gripperTip = p_gripperDrive + [0.035 0 0];
end

% 카메라 방향으로 살짝 띄우기
camDir = campos(ax1) - camtarget(ax1);
camDir = camDir / norm(camDir);
offset = 0.008 * camDir;

p_baseYaw       = p_baseYaw       + offset;
p_shoulderPitch = p_shoulderPitch + offset;
p_elbowPitch    = p_elbowPitch    + offset;
p_wristPitch    = p_wristPitch    + offset;
p_wristRoll     = p_wristRoll     + offset;
p_gripperDrive  = p_gripperDrive  + offset;
p_gripperTip    = p_gripperTip    + offset;

% 검은 링크 구조선
plot3(ax1, ...
    [p_gripperTip(1) p_wristRoll(1) p_wristPitch(1) p_elbowPitch(1) p_shoulderPitch(1) p_baseYaw(1)], ...
    [p_gripperTip(2) p_wristRoll(2) p_wristPitch(2) p_elbowPitch(2) p_shoulderPitch(2) p_baseYaw(2)], ...
    [p_gripperTip(3) p_wristRoll(3) p_wristPitch(3) p_elbowPitch(3) p_shoulderPitch(3) p_baseYaw(3)], ...
    'k-', 'LineWidth', 3);

% 빨간 점
allPts = [p_gripperTip; p_gripperDrive; p_wristRoll; p_wristPitch; p_elbowPitch; p_shoulderPitch; p_baseYaw];
scatter3(ax1, allPts(:,1), allPts(:,2), allPts(:,3), ...
    85, 'r', 'filled', ...
    'MarkerEdgeColor', 'w', ...
    'LineWidth', 1.2);

% L0 ~ L3
drawColorLink(ax1, p_baseYaw,       p_shoulderPitch, [0 0 1],    'L0', [ 0.010  0.000  0.010]);
drawColorLink(ax1, p_shoulderPitch, p_elbowPitch,    [0 0.9 0],  'L1', [ 0.010  0.000  0.010]);
drawColorLink(ax1, p_elbowPitch,    p_wristPitch,    [1 0.9 0],  'L2', [ 0.000  0.000  0.018]);
drawColorLink(ax1, p_wristPitch,    p_wristRoll,     [1 0.45 0], 'L3', [ 0.000  0.000  0.018]);

% 관절 이름 라벨
drawJointLabel(ax1, p_baseYaw,       '베이스yaw',    [-0.080  0.000  0.000], [1 0 0]);
drawJointLabel(ax1, p_shoulderPitch, '어깨 pitch',   [-0.060  0.000  0.000], [1 0 0]);
drawJointLabel(ax1, p_elbowPitch,    '팔꿈치 pitch', [-0.065  0.000 -0.035], [1 0 0]);
drawJointLabel(ax1, p_wristPitch,    '손목 pitch',   [ 0.000  0.000 -0.035], [1 0 0]);
drawJointLabel(ax1, p_wristRoll,     '손목 roll',    [ 0.000  0.000 -0.035], [1 0 0]);
drawJointLabel(ax1, p_gripperDrive,  '그리퍼 구동',  [-0.020  0.000 -0.070], [1 0 0]);
drawJointLabel(ax1, p_gripperTip,    '그리퍼 끝단',  [-0.020  0.000 -0.050], [1 0 0]);

hold(ax1, 'off');

exportgraphics(fig1, fullfile(imageDir, '01_joint_link_structure_labeled.png'), ...
    'Resolution', 300, ...
    'BackgroundColor', 'white');

%% ===================== 6. Joint 정보 표 =====================
nBodies = numel(robot.Bodies);

JointName = cell(nBodies,1);
JointType = cell(nBodies,1);
ChildLink = cell(nBodies,1);

OriginX_mm = zeros(nBodies,1);
OriginY_mm = zeros(nBodies,1);
OriginZ_mm = zeros(nBodies,1);
OffsetDistance_mm = zeros(nBodies,1);

AxisX = NaN(nBodies,1);
AxisY = NaN(nBodies,1);
AxisZ = NaN(nBodies,1);

LowerLimit_rad = NaN(nBodies,1);
UpperLimit_rad = NaN(nBodies,1);
LowerLimit_deg = NaN(nBodies,1);
UpperLimit_deg = NaN(nBodies,1);

for i = 1:nBodies
    body = robot.Bodies{i};
    joint = body.Joint;

    JointName{i} = joint.Name;
    JointType{i} = joint.Type;
    ChildLink{i} = body.Name;

    T = joint.JointToParentTransform;
    xyz_mm = T(1:3,4)' * 1000;

    OriginX_mm(i) = xyz_mm(1);
    OriginY_mm(i) = xyz_mm(2);
    OriginZ_mm(i) = xyz_mm(3);
    OffsetDistance_mm(i) = norm(xyz_mm);

    axisVec = joint.JointAxis;
    if numel(axisVec) == 3
        AxisX(i) = axisVec(1);
        AxisY(i) = axisVec(2);
        AxisZ(i) = axisVec(3);
    end

    lim = joint.PositionLimits;
    if ~isempty(lim) && numel(lim) == 2
        LowerLimit_rad(i) = lim(1);
        UpperLimit_rad(i) = lim(2);
        LowerLimit_deg(i) = rad2deg(lim(1));
        UpperLimit_deg(i) = rad2deg(lim(2));
    end
end

jointInfoTable = table( ...
    JointName, JointType, ChildLink, ...
    OriginX_mm, OriginY_mm, OriginZ_mm, OffsetDistance_mm, ...
    AxisX, AxisY, AxisZ, ...
    LowerLimit_rad, UpperLimit_rad, LowerLimit_deg, UpperLimit_deg, ...
    'VariableNames', { ...
    'JointName', 'JointType', 'ChildLink', ...
    'OriginX_mm', 'OriginY_mm', 'OriginZ_mm', 'OffsetDistance_mm', ...
    'AxisX', 'AxisY', 'AxisZ', ...
    'LowerLimit_rad', 'UpperLimit_rad', 'LowerLimit_deg', 'UpperLimit_deg'});

disp(' ');
disp('=== Joint Information Table ===');
disp(jointInfoTable);

writetable(jointInfoTable, fullfile(tableDir, 'SO101_joint_info.xlsx'));
writetable(jointInfoTable, fullfile(tableDir, 'SO101_joint_info.csv'));

%% ===================== 7. Link 질량 / 무게중심 정보 표 =====================
LinkName = cell(nBodies,1);
Mass_kg = zeros(nBodies,1);

COM_X_mm = zeros(nBodies,1);
COM_Y_mm = zeros(nBodies,1);
COM_Z_mm = zeros(nBodies,1);

Ixx = zeros(nBodies,1);
Iyy = zeros(nBodies,1);
Izz = zeros(nBodies,1);
Iyz = zeros(nBodies,1);
Ixz = zeros(nBodies,1);
Ixy = zeros(nBodies,1);

for i = 1:nBodies
    body = robot.Bodies{i};

    LinkName{i} = body.Name;
    Mass_kg(i) = body.Mass;

    com_mm = body.CenterOfMass * 1000;
    COM_X_mm(i) = com_mm(1);
    COM_Y_mm(i) = com_mm(2);
    COM_Z_mm(i) = com_mm(3);

    inertia = body.Inertia;
    Ixx(i) = inertia(1);
    Iyy(i) = inertia(2);
    Izz(i) = inertia(3);
    Iyz(i) = inertia(4);
    Ixz(i) = inertia(5);
    Ixy(i) = inertia(6);
end

massInfoTable = table( ...
    LinkName, Mass_kg, ...
    COM_X_mm, COM_Y_mm, COM_Z_mm, ...
    Ixx, Iyy, Izz, Iyz, Ixz, Ixy, ...
    'VariableNames', { ...
    'LinkName', 'Mass_kg', ...
    'COM_X_mm', 'COM_Y_mm', 'COM_Z_mm', ...
    'Ixx', 'Iyy', 'Izz', 'Iyz', 'Ixz', 'Ixy'});

totalMass = sum(Mass_kg);

disp(' ');
disp('=== Link Mass Information Table ===');
disp(massInfoTable);
fprintf('URDF 기준 전체 링크 질량 합계: %.4f kg\n', totalMass);

writetable(massInfoTable, fullfile(tableDir, 'SO101_mass_info.xlsx'));
writetable(massInfoTable, fullfile(tableDir, 'SO101_mass_info.csv'));

%% ===================== 8. 움직이는 조인트 이름 추출 =====================
movingJointNames = {};

for i = 1:numel(robot.Bodies)
    joint = robot.Bodies{i}.Joint;
    if ~strcmp(joint.Type, 'fixed')
        movingJointNames{end+1,1} = joint.Name;
    end
end

disp(' ');
disp('=== Moving Joint Names ===');
disp(movingJointNames);

%% ===================== 9. 기본 자세 중력 토크 계산 =====================
tauHome_Nm = gravityTorque(robot, q);
tauHome_Nm = tauHome_Nm(:);
tauHome_kgcm = tauHome_Nm * 10.1972;

if numel(movingJointNames) ~= numel(tauHome_Nm)
    movingJointNames = cell(numel(tauHome_Nm),1);
    for i = 1:numel(tauHome_Nm)
        movingJointNames{i} = sprintf('q%d', i);
    end
end

homeTorqueTable = table( ...
    movingJointNames, ...
    tauHome_Nm, ...
    abs(tauHome_Nm), ...
    tauHome_kgcm, ...
    abs(tauHome_kgcm), ...
    'VariableNames', { ...
    'JointName', ...
    'GravityTorque_Nm', ...
    'AbsGravityTorque_Nm', ...
    'GravityTorque_kgcm', ...
    'AbsGravityTorque_kgcm'});

disp(' ');
disp('=== Home Configuration Gravity Torque ===');
disp(homeTorqueTable);

writetable(homeTorqueTable, fullfile(tableDir, 'SO101_gravity_torque_home.xlsx'));
writetable(homeTorqueTable, fullfile(tableDir, 'SO101_gravity_torque_home.csv'));

%% ===================== 10. 랜덤 자세 최대 중력 토크 =====================
numJoints = numel(tauHome_Nm);
maxTau_Nm = zeros(numJoints,1);

for k = 1:Nsample
    qRand = randomConfiguration(robot);
    tau = abs(gravityTorque(robot, qRand));
    tau = tau(:);
    maxTau_Nm = max(maxTau_Nm, tau);
end

maxTau_kgcm = maxTau_Nm * 10.1972;
maxTauWithSF_kgcm = maxTau_kgcm * safetyFactor;

maxTorqueTable = table( ...
    movingJointNames, ...
    maxTau_Nm, ...
    maxTau_kgcm, ...
    maxTauWithSF_kgcm, ...
    'VariableNames', { ...
    'JointName', ...
    'MaxGravityTorque_Nm', ...
    'MaxGravityTorque_kgcm', ...
    'RequiredTorqueWithSafetyFactor_kgcm'});

disp(' ');
disp('=== Random Configuration Max Gravity Torque ===');
disp(maxTorqueTable);

writetable(maxTorqueTable, fullfile(tableDir, 'SO101_max_gravity_torque_random.xlsx'));
writetable(maxTorqueTable, fullfile(tableDir, 'SO101_max_gravity_torque_random.csv'));

%% ===================== 11. Payload 조건별 계산 =====================
payloadResultTable = table();

for pIdx = 1:numel(payloadMasses)

    payloadMass = payloadMasses(pIdx);

    robotP = importrobot(urdfFile);
    robotP.DataFormat = 'row';
    robotP.Gravity = [0 0 -9.81];

    if isempty(endEffectorName)
        eeName = robotP.BodyNames{end};
    else
        eeName = endEffectorName;
    end

    if payloadMass > 0
        payloadBodyName = sprintf('payload_%dg', round(payloadMass*1000));
        payloadJointName = sprintf('payload_joint_%dg', round(payloadMass*1000));

        payloadBody = rigidBody(payloadBodyName);
        payloadBody.Mass = payloadMass;
        payloadBody.CenterOfMass = [0 0 0];
        payloadBody.Inertia = [1e-6 1e-6 1e-6 0 0 0];

        payloadJoint = rigidBodyJoint(payloadJointName, 'fixed');

        Tpayload = eye(4);
        Tpayload(1:3,4) = payloadOffsetFromEE(:);

        setFixedTransform(payloadJoint, Tpayload);
        payloadBody.Joint = payloadJoint;

        addBody(robotP, payloadBody, eeName);
    end

    movingJointNamesP = {};
    for i = 1:numel(robotP.Bodies)
        joint = robotP.Bodies{i}.Joint;
        if ~strcmp(joint.Type, 'fixed')
            movingJointNamesP{end+1,1} = joint.Name;
        end
    end

    tauTemp = gravityTorque(robotP, homeConfiguration(robotP));
    tauTemp = tauTemp(:);

    if numel(movingJointNamesP) ~= numel(tauTemp)
        movingJointNamesP = cell(numel(tauTemp),1);
        for i = 1:numel(tauTemp)
            movingJointNamesP{i} = sprintf('q%d', i);
        end
    end

    maxTauPayload_Nm = zeros(numel(tauTemp),1);

    for k = 1:Nsample
        qRand = randomConfiguration(robotP);
        tau = abs(gravityTorque(robotP, qRand));
        tau = tau(:);
        maxTauPayload_Nm = max(maxTauPayload_Nm, tau);
    end

    maxTauPayload_kgcm = maxTauPayload_Nm * 10.1972;
    requiredWithSF_kgcm = maxTauPayload_kgcm * safetyFactor;

    tempTable = table( ...
        repmat(payloadMass, numel(movingJointNamesP), 1), ...
        repmat({eeName}, numel(movingJointNamesP), 1), ...
        movingJointNamesP, ...
        maxTauPayload_Nm, ...
        maxTauPayload_kgcm, ...
        requiredWithSF_kgcm, ...
        'VariableNames', { ...
        'Payload_kg', ...
        'PayloadAttachedLink', ...
        'JointName', ...
        'MaxTorque_Nm', ...
        'MaxTorque_kgcm', ...
        'RequiredTorqueWithSafetyFactor_kgcm'});

    payloadResultTable = [payloadResultTable; tempTable];
end

disp(' ');
disp('=== Payload Torque Result ===');
disp(payloadResultTable);

writetable(payloadResultTable, fullfile(tableDir, 'SO101_payload_torque_result.xlsx'));
writetable(payloadResultTable, fullfile(tableDir, 'SO101_payload_torque_result.csv'));

%% ===================== 12. 서보 후보 표 =====================
ServoModel = { ...
    'STS3215 7.4V 19kg class'; ...
    'STS3215 12V 30kg class'};

Voltage_V = [7.4; 12.0];
StallTorque_kgcm = [19.5; 30.0];
Note = { ...
    '기본 SO-101 구동용 후보'; ...
    '더 높은 토크와 12V 구성을 위한 후보'};

servoCompareTable = table(ServoModel, Voltage_V, StallTorque_kgcm, Note, ...
    'VariableNames', {'ServoModel', 'Voltage_V', 'StallTorque_kgcm', 'Note'});

disp(' ');
disp('=== Servo Candidate Comparison ===');
disp(servoCompareTable);

writetable(servoCompareTable, fullfile(tableDir, 'SO101_servo_candidate_comparison.xlsx'));
writetable(servoCompareTable, fullfile(tableDir, 'SO101_servo_candidate_comparison.csv'));

%% ===================== 13. 완료 메시지 =====================
disp(' ');
disp('=== 완료 ===');
fprintf('이미지 저장 위치: %s\n', imageDir);
fprintf('표 저장 위치: %s\n', tableDir);
fprintf('URDF 기준 전체 링크 질량 합계: %.4f kg\n', totalMass);
fprintf('랜덤 샘플링 개수: %d\n', Nsample);
fprintf('안전율: %.2f\n', safetyFactor);

%% ===================== 로컬 함수들 =====================
function p = localGetJointPos(jname, jointNamesFromURDF, childLinks, linkPos)
    idx = find(strcmp(jointNamesFromURDF, jname), 1);

    if isempty(idx)
        error('joint "%s" 를 찾지 못했습니다.', jname);
    end

    childName = childLinks{idx};

    if ~isKey(linkPos, childName)
        error('child link "%s" 위치를 찾지 못했습니다.', childName);
    end

    p = linkPos(childName);
end

function drawColorLink(ax, p1, p2, linkColor, labelText, textOffset)
    plot3(ax, [p1(1) p2(1)], [p1(2) p2(2)], [p1(3) p2(3)], ...
        '-', 'Color', linkColor, 'LineWidth', 3.5);

    v1 = p1 + [0 0 0.018];
    v2 = p2 + [0 0 0.018];

    plot3(ax, [p1(1) v1(1)], [p1(2) v1(2)], [p1(3) v1(3)], ...
        '-', 'Color', linkColor, 'LineWidth', 2.5);
    plot3(ax, [p2(1) v2(1)], [p2(2) v2(2)], [p2(3) v2(3)], ...
        '-', 'Color', linkColor, 'LineWidth', 2.5);

    pmid = (p1 + p2) / 2;
    tpos = pmid + textOffset;

    text(ax, tpos(1), tpos(2), tpos(3), labelText, ...
        'FontSize', 18, ...
        'FontWeight', 'bold', ...
        'Color', linkColor, ...
        'HorizontalAlignment', 'center');
end

function drawJointLabel(ax, pJoint, labelText, textOffset, lineColor)
    tpos = pJoint + textOffset;

    plot3(ax, [pJoint(1) tpos(1)], ...
              [pJoint(2) tpos(2)], ...
              [pJoint(3) tpos(3)], ...
              '-', 'Color', lineColor, 'LineWidth', 2.5);

    text(ax, tpos(1), tpos(2), tpos(3), labelText, ...
        'FontSize', 12, ...
        'FontWeight', 'normal', ...
        'Color', [0 0 0], ...
        'HorizontalAlignment', 'center');
end