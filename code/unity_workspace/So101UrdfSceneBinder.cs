using UnityEngine;

/// <summary>
/// SO-101 URDF hierarchy auto binder.
/// Attach this to SO101_Env_00_Source and run Context Menu:
/// "SO101/Auto Bind Current URDF Scene".
///
/// URDF joint -> Unity ArticulationBody mapping used here:
/// shoulder_pan  -> shoulder_link ArticulationBody
/// shoulder_lift -> upper_arm_link ArticulationBody
/// elbow_flex    -> lower_arm_link ArticulationBody
/// wrist_flex    -> wrist_link ArticulationBody
/// wrist_roll    -> gripper_link ArticulationBody
/// gripper       -> moving_jaw_so101_v1_link ArticulationBody
/// gripper_frame_link is used as the default end-effector / grip attach point
/// unless a GripMouthCenter object already exists under the arm.
/// </summary>
public class So101UrdfSceneBinder : MonoBehaviour
{
    [Header("Scene Root")]
    public Transform environmentRoot;
    public Transform dualArmRobotRoot;
    public Transform leftArmRoot;
    public Transform rightArmRoot;
    public Transform placeTarget;
    public Transform workspaceSurface;

    [Header("Generated / Bound Controllers")]
    public So101ArmPickPlaceRunner leftRunner;
    public So101ArmPickPlaceRunner rightRunner;
    public So101DualArmTaskManager taskManager;
    public So101WorkspaceAutoCubeManagerLite cubeManager;
    public So101SimpleGATrainer gaTrainer;

    [Header("Options")]
    public bool useShoulderLinkAsWorkspaceAnchor = true;
    public bool preferGripMouthCenterIfExists = true;
    public bool disableRunnerKeyboard = true;
    public bool enableTaskManagerKeyboard = true;
    public bool createMissingObjects = true;
    public bool logDetails = true;

    [Header("Default Runner Values")]
    public float gripperOpenDeg = 100f;
    public float gripperCloseDeg = -10f;
    public float topDownWristTargetDeg = 90f;
    public float cubeMass = 0.25f;

    private void Reset()
    {
        environmentRoot = transform;
        AutoFindSceneRootsOnly();
    }

    [ContextMenu("SO101/Auto Find Scene Roots Only")]
    public void AutoFindSceneRootsOnly()
    {
        if (environmentRoot == null) environmentRoot = transform;
        if (dualArmRobotRoot == null) dualArmRobotRoot = FindChildContains(environmentRoot, "DualArm_Robot");
        if (leftArmRoot == null && dualArmRobotRoot != null) leftArmRoot = FindChildContains(dualArmRobotRoot, "Left_arms");
        if (rightArmRoot == null && dualArmRobotRoot != null) rightArmRoot = FindChildContains(dualArmRobotRoot, "Right_arms");
        if (placeTarget == null) placeTarget = FindChildContains(environmentRoot, "PlaceTarget");
        if (workspaceSurface == null || workspaceSurface.name == "WorkspaceCenter")
        {
            Transform foundWorkspaceSurface = FindWorkspaceSurface(environmentRoot);
            if (foundWorkspaceSurface != null) workspaceSurface = foundWorkspaceSurface;
        }
    }

    [ContextMenu("SO101/Auto Bind Current URDF Scene")]
    public void AutoBindCurrentUrdfScene()
    {
        AutoFindSceneRootsOnly();

        if (environmentRoot == null)
        {
            Debug.LogError("[SO101-Binder] environmentRoot is null. Put this component on SO101_Env_00_Source or assign it manually.");
            return;
        }

        if (createMissingObjects)
        {
            leftRunner = GetOrCreateComponent<So101ArmPickPlaceRunner>("SO101_LeftRunner", leftRunner);
            rightRunner = GetOrCreateComponent<So101ArmPickPlaceRunner>("SO101_RightRunner", rightRunner);
            taskManager = GetOrCreateComponent<So101DualArmTaskManager>("SO101_DualArmTaskManager", taskManager);

            Transform autoTest = FindDirectChild(environmentRoot, "AutoTestSystem");
            if (autoTest == null)
            {
                GameObject obj = new GameObject("AutoTestSystem");
                obj.transform.SetParent(environmentRoot, false);
                autoTest = obj.transform;
            }
            if (cubeManager == null) cubeManager = autoTest.GetComponent<So101WorkspaceAutoCubeManagerLite>();
            if (cubeManager == null) cubeManager = autoTest.gameObject.AddComponent<So101WorkspaceAutoCubeManagerLite>();

            gaTrainer = GetOrCreateComponent<So101SimpleGATrainer>("SO101_GATrainer", gaTrainer);
        }

        BindRunner(leftRunner, leftArmRoot, "LeftArm", So101ArmPickPlaceRunner.ArmSide.Left);
        BindRunner(rightRunner, rightArmRoot, "RightArm", So101ArmPickPlaceRunner.ArmSide.Right);

        // 오른팔은 좌표/Transform을 복사하지 않고, 왼팔에서 성공한 "방법/튜닝값"만 실행 직전에 따라간다.
        // 오른팔 관절/AttackPoint/PlaceTarget/workspace 참조는 오른팔 기준으로 유지된다.
        if (rightRunner != null && leftRunner != null)
        {
            rightRunner.useMethodTuningSource = true;
            rightRunner.methodTuningSourceRunner = leftRunner;
            rightRunner.copyMethodTuningFromSourceOnPick = true;
            rightRunner.copyMethodTuningFromSourceOnPlace = true;
            rightRunner.copyJointDirectionSignsFromMethodSource = false;
            rightRunner.copyVectorOffsetsFromMethodSource = false;
            rightRunner.logMethodTuningMirror = true;
        }

        if (leftRunner != null)
        {
            leftRunner.useMethodTuningSource = false;
            leftRunner.methodTuningSourceRunner = null;
        }

        BindTaskManager();
        BindCubeManager();
        BindGaTrainer();

        ValidateAndLog();
    }

    private T GetOrCreateComponent<T>(string objectName, T current) where T : Component
    {
        if (current != null) return current;
        Transform t = FindDirectChild(environmentRoot, objectName);
        if (t == null)
        {
            GameObject obj = new GameObject(objectName);
            obj.transform.SetParent(environmentRoot, false);
            t = obj.transform;
        }
        T c = t.GetComponent<T>();
        if (c == null) c = t.gameObject.AddComponent<T>();
        return c;
    }

    private void BindRunner(So101ArmPickPlaceRunner runner, Transform armRoot, string name, So101ArmPickPlaceRunner.ArmSide side)
    {
        if (runner == null || armRoot == null) return;

        runner.runnerName = name;
        runner.armSide = side;
        runner.enableKeyboardControl = !disableRunnerKeyboard;
        runner.blockMass = cubeMass;

        runner.shoulderPan = FindArticulationBodyExact(armRoot, "shoulder_link");
        runner.shoulderLift = FindArticulationBodyExact(armRoot, "upper_arm_link");
        runner.elbowFlex = FindArticulationBodyExact(armRoot, "lower_arm_link");
        runner.wristFlex = FindArticulationBodyExact(armRoot, "wrist_link");
        runner.wristRoll = FindArticulationBodyExact(armRoot, "gripper_link");
        runner.gripper = FindArticulationBodyExact(armRoot, "moving_jaw_so101_v1_link");
        runner.wristPoseJoint = runner.wristFlex;

        Transform shoulderLink = FindChildExact(armRoot, "shoulder_link");
        Transform baseLink = FindChildExact(armRoot, "base_link");
        runner.workspaceAnchor = useShoulderLinkAsWorkspaceAnchor && shoulderLink != null ? shoulderLink : baseLink;

        Transform ee = FindGripReferenceForSide(armRoot, side);

        runner.endEffector = ee;
        runner.gripAttachPoint = ee;
        runner.fixedJointAnchor = ee;
        runner.attackPointOverride = ee;
        runner.useAttackPointOverride = true;
        runner.placeTarget = placeTarget;
        runner.workspaceSurface = workspaceSurface;
        runner.gripperOpenDeg = gripperOpenDeg;
        runner.gripperCloseDeg = gripperCloseDeg;
        runner.topDownWristTargetDeg = topDownWristTargetDeg;

        // 중앙 파지 기본값: 물체 윗부분이 아니라 Bounds X/Y/Z 정중앙을 Grasp 목표로 사용한다.
        runner.graspObjectCenterHeight = true;
        runner.graspObjectCenterXYZ = true;
        runner.objectCenterGraspYOffset = 0f;
        runner.objectCenterGraspOffset = Vector3.zero;
        runner.alignFromObjectCenterHeight = true;
        runner.alignHeightAboveObjectCenterForCenterGrasp = 0.04f;
        runner.preGraspFromObjectTop = true;
        runner.preGraspClearanceAboveObjectTop = 0.08f;
        runner.aimLowerPartOfObject = false;

        // Soft grip 기본값: 완전히 세게 닫지 않고, 중심에 충분히 가까울 때만 파지 보조 attach를 허용한다.
        runner.useSoftGripClose = true;
        runner.softGripperCloseDeg = 25f;
        runner.softCloseSteps = 24;
        runner.softCloseHoldSeconds = 0.25f;
        runner.requireAttackNearObjectCenterBeforeClose = true;
        runner.maxAttackToCenterBeforeClose = 0.035f;
        runner.enableCenterMicroCorrectionBeforeClose = true;
        runner.centerMicroCorrectionAttempts = 3;
        runner.centerMicroCorrectionSteps = 20;
        runner.centerMicroCorrectionAcceptError = 0.018f;
        runner.maxXzCenterErrorBeforeClose = 0.025f;
        runner.maxYCenterErrorBeforeClose = 0.018f;
        runner.holdPoseWhenCenteringFails = true;
        runner.holdOnCenteringFailSeconds = 0.60f;
        runner.showSequenceButtons = true;
        runner.useCenterDistanceAttachGate = true;
        runner.softAttachCenterDistance = 0.04f;
        runner.useSoftGripForceLimit = true;
        runner.softGripperForceLimit = 70f;

        // Object-sized soft grip: 물체 크기만큼만 닫고, 낚아채듯 큰 리프트를 하지 않는다.
        runner.useObjectSizeBasedSoftGrip = true;
        runner.referenceObjectSize = 0.03f;
        runner.referenceObjectSizeCloseDeg = 25f;
        runner.objectSizeCloseDegPerMeter = 800f;
        runner.softGripExtraSqueezeDeg = 2f;
        runner.minObjectSizedCloseDeg = 10f;
        runner.maxObjectSizedCloseDeg = 45f;
        runner.settleAtObjectCenterBeforeClose = true;
        runner.centerSettleBeforeCloseSeconds = 0.20f;
        runner.gripSettleAfterCloseSeconds = 0.20f;
        runner.useMinimalEeLiftAfterGrip = true;
        runner.verifiedLiftGapMargin = 0.005f;
        runner.minEeLiftAfterGrip = 0.012f;
        runner.maxEeLiftAfterGrip = 0.035f;
        runner.minimalLiftSteps = 28;
        if (runner.tuning != null)
        {
            runner.tuning.useJointSpacePickLift = false;
            runner.tuning.preLiftHeight = 0.02f;
        }

        runner.fingerColliders = CollectCollidersForGrip(armRoot);
    }


    private Transform FindGripReferenceForSide(Transform armRoot, So101ArmPickPlaceRunner.ArmSide side)
    {
        if (armRoot == null) return null;

        Transform ee = null;

        // User scene convention:
        // Left attack / grip point  = GripMouthMarker under Left_GripMouthCenter
        // Right attack / grip point = Right_GripMouthCenter
        if (side == So101ArmPickPlaceRunner.ArmSide.Left)
        {
            Transform leftCenter = FindChildExact(armRoot, "Left_GripMouthCenter");
            if (leftCenter != null)
            {
                ee = FindChildExact(leftCenter, "GripMouthMarker");
                if (ee == null) ee = leftCenter;
            }

            if (ee == null)
            {
                ee = FindChildExact(armRoot, "GripMouthMarker");
            }

            if (ee == null)
            {
                ee = FindChildContains(armRoot, "GripMouthMarker");
            }

            if (ee == null)
            {
                ee = FindChildContains(armRoot, "Left_GripMouthCenter");
            }
        }
        else
        {
            ee = FindChildExact(armRoot, "Right_GripMouthCenter");

            if (ee == null)
            {
                Transform rightCenter = FindChildContains(armRoot, "Right_GripMouthCenter");
                if (rightCenter != null) ee = rightCenter;
            }

            if (ee == null)
            {
                ee = FindChildContains(armRoot, "GripMouthCenter");
            }
        }

        if (ee == null && preferGripMouthCenterIfExists)
        {
            ee = FindChildContains(armRoot, "GripMouthCenter");
        }

        if (ee == null) ee = FindChildExact(armRoot, "gripper_frame_link");
        if (ee == null) ee = FindChildExact(armRoot, "gripper_link");

        if (logDetails)
        {
            Debug.Log("[SO101-Binder] Grip reference selected. side=" + side
                      + " ee=" + (ee != null ? ee.name : "NULL"));
        }

        return ee;
    }

    private void BindTaskManager()
    {
        if (taskManager == null) return;
        taskManager.leftRunner = leftRunner;
        taskManager.rightRunner = rightRunner;
        taskManager.placeTarget = placeTarget;
        taskManager.workspaceSurface = workspaceSurface;
        taskManager.cubeMass = cubeMass;
        taskManager.enableKeyboardControl = enableTaskManagerKeyboard;
        taskManager.selectionMode = So101DualArmTaskManager.ArmSelectionMode.NearestWorkspaceAnchor;
        taskManager.splitReference = environmentRoot;
    }

    private void BindCubeManager()
    {
        if (cubeManager == null) return;
        cubeManager.taskManager = taskManager;
        cubeManager.workspaceSurface = workspaceSurface;
        cubeManager.placeTarget = placeTarget;
        cubeManager.leftArmAnchor = leftRunner != null ? leftRunner.workspaceAnchor : null;
        cubeManager.rightArmAnchor = rightRunner != null ? rightRunner.workspaceAnchor : null;
        cubeManager.cubeMass = cubeMass;
        cubeManager.deletePreviousCube = true;
        cubeManager.spawnMode = So101WorkspaceAutoCubeManagerLite.SpawnMode.AlternateLeftRight;
        cubeManager.minRadius = 0.30f;
        cubeManager.maxRadius = 0.37f;
        cubeManager.halfAngleDeg = 35f;
    }

    private void BindGaTrainer()
    {
        if (gaTrainer == null) return;
        gaTrainer.taskManager = taskManager;
        gaTrainer.cubeManager = cubeManager;
        gaTrainer.runOnPlay = false;
        gaTrainer.populationSize = 4;
        gaTrainer.generations = 2;
        gaTrainer.episodesPerCandidate = 1;
    }

    private Collider[] CollectCollidersForGrip(Transform armRoot)
    {
        Transform gripperLink = FindChildExact(armRoot, "gripper_link");
        Transform movingJaw = FindChildExact(armRoot, "moving_jaw_so101_v1_link");

        System.Collections.Generic.List<Collider> list = new System.Collections.Generic.List<Collider>();
        if (gripperLink != null) list.AddRange(gripperLink.GetComponentsInChildren<Collider>(true));
        if (movingJaw != null) list.AddRange(movingJaw.GetComponentsInChildren<Collider>(true));
        return list.ToArray();
    }

    [ContextMenu("SO101/Validate Binding")]
    public void ValidateAndLog()
    {
        if (!logDetails) return;

        Debug.Log("[SO101-Binder] ===== URDF Binding Check =====");
        LogRunner(leftRunner, "LEFT");
        LogRunner(rightRunner, "RIGHT");
        Debug.Log("[SO101-Binder] TaskManager=" + NameOf(taskManager)
                  + " CubeManager=" + NameOf(cubeManager)
                  + " GATrainer=" + NameOf(gaTrainer)
                  + " PlaceTarget=" + NameOf(placeTarget)
                  + " Workspace=" + NameOf(workspaceSurface));
    }

    private void LogRunner(So101ArmPickPlaceRunner r, string label)
    {
        if (r == null)
        {
            Debug.LogWarning("[SO101-Binder] " + label + " runner is NULL");
            return;
        }

        Debug.Log("[SO101-Binder] " + label
                  + " runner=" + r.runnerName
                  + " shoulderPan=" + NameOf(r.shoulderPan)
                  + " shoulderLift=" + NameOf(r.shoulderLift)
                  + " elbow=" + NameOf(r.elbowFlex)
                  + " wristFlex=" + NameOf(r.wristFlex)
                  + " wristRoll=" + NameOf(r.wristRoll)
                  + " gripper=" + NameOf(r.gripper)
                  + " ee=" + NameOf(r.endEffector)
                  + " anchor=" + NameOf(r.workspaceAnchor)
                  + " colliders=" + (r.fingerColliders == null ? 0 : r.fingerColliders.Length));
    }

    private ArticulationBody FindArticulationBodyExact(Transform root, string exactName)
    {
        Transform t = FindChildExact(root, exactName);
        if (t == null) return null;
        return t.GetComponent<ArticulationBody>();
    }

    private Transform FindDirectChild(Transform root, string exactName)
    {
        if (root == null) return null;
        for (int i = 0; i < root.childCount; i++)
        {
            Transform child = root.GetChild(i);
            if (child.name == exactName) return child;
        }
        return null;
    }

    private Transform FindChildExact(Transform root, string exactName)
    {
        if (root == null) return null;
        Transform[] all = root.GetComponentsInChildren<Transform>(true);
        foreach (Transform t in all)
        {
            if (t.name == exactName) return t;
        }
        return null;
    }


    private Transform FindWorkspaceSurface(Transform root)
    {
        if (root == null) return null;

        // 1순위: SO101_Env_00_Source 바로 아래의 실제 주황색 작업판 "workspace"
        Transform direct = root.Find("workspace");
        if (direct != null)
        {
            return direct;
        }

        // 2순위: 이름이 정확히 workspace / Workspace 이면서 Renderer 또는 Collider가 있는 오브젝트
        Transform[] all = root.GetComponentsInChildren<Transform>(true);
        foreach (Transform t in all)
        {
            if ((t.name == "workspace" || t.name == "Workspace")
                && (t.GetComponent<Renderer>() != null || t.GetComponent<Collider>() != null))
            {
                return t;
            }
        }

        // 3순위: 이름이 workspace를 포함하지만 WorkspaceCenter가 아닌 오브젝트
        foreach (Transform t in all)
        {
            if (t.name.ToLower().Contains("workspace") && t.name != "WorkspaceCenter")
            {
                if (t.GetComponent<Renderer>() != null || t.GetComponent<Collider>() != null)
                {
                    return t;
                }
            }
        }

        // 4순위: WorkspaceCenter는 로봇 내부 마커일 가능성이 높아서 최후 fallback
        foreach (Transform t in all)
        {
            if (t.name == "WorkspaceCenter")
            {
                Debug.LogWarning("[SO101-Binder] WorkspaceCenter selected as fallback. "
                    + "실제 주황색 판 오브젝트 'workspace'를 Workspace Surface에 직접 넣는 것을 권장합니다.");
                return t;
            }
        }

        return null;
    }

    private Transform FindChildContains(Transform root, string keyword)
    {
        if (root == null || string.IsNullOrEmpty(keyword)) return null;
        string key = keyword.ToLowerInvariant();
        Transform[] all = root.GetComponentsInChildren<Transform>(true);
        foreach (Transform t in all)
        {
            if (t.name.ToLowerInvariant().Contains(key)) return t;
        }
        return null;
    }

    private string NameOf(Object obj)
    {
        return obj != null ? obj.name : "NULL";
    }
}
