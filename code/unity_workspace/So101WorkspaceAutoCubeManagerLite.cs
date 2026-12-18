using UnityEngine;

public class So101WorkspaceAutoCubeManagerLite : MonoBehaviour
{
    public enum SpawnMode
    {
        LeftOnly,
        RightOnly,
        AlternateLeftRight,
        RandomBoth
    }

    [Header("References")]
    public So101DualArmTaskManager taskManager;
    public Transform workspaceSurface;
    public Transform placeTarget;
    public Transform leftArmAnchor;
    public Transform rightArmAnchor;

    [Header("Auto Spawn Control")]
    public bool enableAutoSpawn = true;
    public bool spawnOnPlay = true;
    public bool assignToTaskManager = true;
    public KeyCode manualSpawnKey = KeyCode.F6;
    public bool logDebug = true;

    [Header("Cube")]
    public GameObject cubePrefab;
    public string cubeNamePrefix = "AutoCube";
    public Vector3 cubeScale = new Vector3(0.03f, 0.03f, 0.03f);
    public float cubeMass = 0.25f;
    public float cubeSurfaceOffset = 0.003f;
    public bool deletePreviousCube = true;
    public bool makeCubeBrightGreen = true;

    [Header("Spawn Area")]
    public SpawnMode spawnMode = SpawnMode.LeftOnly;
    public float minRadius = 0.30f;
    public float maxRadius = 0.37f;
    public float halfAngleDeg = 35f;
    public float leftYawOffsetDeg = 0f;
    public float rightYawOffsetDeg = 0f;
    public float avoidPlaceTargetRadius = 0.12f;
    public int maxSpawnTryCount = 200;
    public bool useFallbackSpawnIfRandomFails = true;

    [Header("Runtime")]
    public GameObject currentCube;
    public Transform currentCubeTransform;
    public string lastSpawnedSide = "None";
    public int spawnCount = 0;
    public string lastResult = "None";
    public Vector3 lastSpawnPosition;

    private int alternateIndex;

    private void Reset()
    {
        enableAutoSpawn = true;
        spawnOnPlay = true;
        assignToTaskManager = true;
        manualSpawnKey = KeyCode.F6;
        spawnMode = SpawnMode.LeftOnly;
        cubeScale = new Vector3(0.03f, 0.03f, 0.03f);
        cubeMass = 0.25f;
        cubeSurfaceOffset = 0.003f;
        minRadius = 0.30f;
        maxRadius = 0.37f;
        halfAngleDeg = 35f;
        avoidPlaceTargetRadius = 0.12f;
        maxSpawnTryCount = 200;
        useFallbackSpawnIfRandomFails = true;
    }

    private void Awake()
    {
        AutoFindMissingReferences();
    }

    private void Start()
    {
        AutoFindMissingReferences();

        if (enableAutoSpawn && spawnOnPlay)
        {
            SpawnNextCubeAndAssign();
        }
        else
        {
            Log("Auto spawn disabled. enableAutoSpawn=" + enableAutoSpawn + ", spawnOnPlay=" + spawnOnPlay);
        }
    }

    private void Update()
    {
        if (Input.GetKeyDown(manualSpawnKey))
        {
            Log("Manual spawn key pressed: " + manualSpawnKey);
            SpawnNextCubeAndAssign();
        }
    }

    [ContextMenu("SO101 / Spawn Cube And Assign Now")]
    public Transform SpawnNextCubeAndAssign()
    {
        AutoFindMissingReferences();

        if (!enableAutoSpawn)
        {
            Log("Spawn blocked: enableAutoSpawn is false.");
            return null;
        }

        if (deletePreviousCube && currentCube != null)
        {
            Destroy(currentCube);
            currentCube = null;
            currentCubeTransform = null;
        }

        string side = ChooseSide();
        Transform anchor = side == "Left" ? leftArmAnchor : rightArmAnchor;

        if (anchor == null)
        {
            lastResult = "Failed: missing " + side + " arm anchor";
            Debug.LogWarning("[SO101-CubeLite] " + lastResult);
            return null;
        }

        float surfaceY = GetWorkspaceTopY();
        Vector3 position;
        bool found = TryFindSpawnPosition(anchor, side, surfaceY, out position);

        if (!found)
        {
            if (!useFallbackSpawnIfRandomFails)
            {
                lastResult = "Failed: random spawn not found";
                Debug.LogWarning("[SO101-CubeLite] " + lastResult);
                return null;
            }

            position = MakeFallbackPosition(anchor, side, surfaceY);
            Log("Random spawn failed. Use fallback position: " + position.ToString("F4"));
        }

        GameObject cube = CreateCube(position);
        currentCube = cube;
        currentCubeTransform = cube.transform;
        spawnCount++;
        lastSpawnedSide = side;
        lastSpawnPosition = position;
        lastResult = "Spawned " + cube.name + " / " + side;

        if (assignToTaskManager && taskManager != null)
        {
            taskManager.AssignCube(cube.transform);
            taskManager.placeTarget = placeTarget;
            taskManager.workspaceSurface = workspaceSurface;
            taskManager.cubeMass = cubeMass;
            Log("Assigned cube to TaskManager: " + cube.name);
        }
        else
        {
            Debug.LogWarning("[SO101-CubeLite] Cube spawned but not assigned. assignToTaskManager="
                             + assignToTaskManager + ", taskManager=" + taskManager);
        }

        Debug.Log("[SO101-CubeLite] " + lastResult + " pos=" + position.ToString("F4"));
        return currentCubeTransform;
    }

    private void AutoFindMissingReferences()
    {
        if (taskManager == null)
        {
            taskManager = FindObjectOfType<So101DualArmTaskManager>();
        }

        if (workspaceSurface == null)
        {
            GameObject go = GameObject.Find("workspace");
            if (go == null) go = GameObject.Find("Workspace");
            if (go == null) go = GameObject.Find("WorkspaceCenter");
            if (go != null) workspaceSurface = go.transform;
        }

        if (placeTarget == null)
        {
            GameObject go = GameObject.Find("PlaceTarget");
            if (go != null) placeTarget = go.transform;
        }

        if (leftArmAnchor == null)
        {
            leftArmAnchor = FindByNameContains("Left_arms", "shoulder_link");
        }

        if (rightArmAnchor == null)
        {
            rightArmAnchor = FindByNameContains("Right_arms", "shoulder_link");
        }
    }

    private Transform FindByNameContains(string rootNamePart, string targetName)
    {
        Transform[] all = FindObjectsOfType<Transform>(true);
        foreach (Transform t in all)
        {
            if (t.name != targetName) continue;

            Transform p = t;
            while (p != null)
            {
                if (p.name.Contains(rootNamePart)) return t;
                p = p.parent;
            }
        }

        return null;
    }

    private string ChooseSide()
    {
        switch (spawnMode)
        {
            case SpawnMode.LeftOnly:
                return "Left";
            case SpawnMode.RightOnly:
                return "Right";
            case SpawnMode.RandomBoth:
                return Random.value < 0.5f ? "Left" : "Right";
            case SpawnMode.AlternateLeftRight:
            default:
                string side = (alternateIndex % 2 == 0) ? "Left" : "Right";
                alternateIndex++;
                return side;
        }
    }

    private bool TryFindSpawnPosition(Transform anchor, string side, float surfaceY, out Vector3 result)
    {
        result = Vector3.zero;

        Vector3 center = anchor.position;
        center.y = surfaceY;

        Vector3 forward = GetForwardDirection(anchor, side);
        Quaternion yawRot = Quaternion.AngleAxis(side == "Left" ? leftYawOffsetDeg : rightYawOffsetDeg, Vector3.up);
        forward = yawRot * forward;
        forward.y = 0f;

        if (forward.sqrMagnitude < 0.0001f) forward = Vector3.forward;
        forward.Normalize();

        for (int i = 0; i < Mathf.Max(1, maxSpawnTryCount); i++)
        {
            float radius = Random.Range(minRadius, maxRadius);
            float angle = Random.Range(-halfAngleDeg, halfAngleDeg);
            Vector3 dir = Quaternion.AngleAxis(angle, Vector3.up) * forward;
            Vector3 p = center + dir.normalized * radius;
            p.y = surfaceY + cubeScale.y * 0.5f + cubeSurfaceOffset;

            if (placeTarget != null)
            {
                Vector2 a = new Vector2(p.x, p.z);
                Vector2 b = new Vector2(placeTarget.position.x, placeTarget.position.z);
                if (Vector2.Distance(a, b) < avoidPlaceTargetRadius) continue;
            }

            result = p;
            return true;
        }

        return false;
    }

    private Vector3 MakeFallbackPosition(Transform anchor, string side, float surfaceY)
    {
        Vector3 forward = GetForwardDirection(anchor, side);
        forward.y = 0f;
        if (forward.sqrMagnitude < 0.0001f) forward = side == "Left" ? Vector3.right : Vector3.left;
        forward.Normalize();

        float radius = Mathf.Clamp((minRadius + maxRadius) * 0.5f, 0.05f, 1.0f);
        Vector3 p = anchor.position + forward * radius;
        p.y = surfaceY + cubeScale.y * 0.5f + cubeSurfaceOffset;
        return p;
    }

    private Vector3 GetForwardDirection(Transform anchor, string side)
    {
        if (workspaceSurface != null)
        {
            Bounds b = GetWorkspaceBounds();
            Vector3 center = b.center;
            Vector3 toCenter = center - anchor.position;
            toCenter.y = 0f;
            if (toCenter.sqrMagnitude > 0.0001f) return toCenter.normalized;
        }

        return side == "Left" ? Vector3.right : Vector3.left;
    }

    private float GetWorkspaceTopY()
    {
        if (workspaceSurface == null)
        {
            return 0f;
        }

        Collider c = workspaceSurface.GetComponent<Collider>();
        if (c != null) return c.bounds.max.y;

        Renderer r = workspaceSurface.GetComponent<Renderer>();
        if (r != null) return r.bounds.max.y;

        return workspaceSurface.position.y;
    }

    private Bounds GetWorkspaceBounds()
    {
        if (workspaceSurface == null)
        {
            return new Bounds(Vector3.zero, new Vector3(1f, 0.01f, 1f));
        }

        Collider c = workspaceSurface.GetComponent<Collider>();
        if (c != null) return c.bounds;

        Renderer r = workspaceSurface.GetComponent<Renderer>();
        if (r != null) return r.bounds;

        return new Bounds(workspaceSurface.position, new Vector3(1f, 0.01f, 1f));
    }

    private GameObject CreateCube(Vector3 position)
    {
        GameObject cube;

        if (cubePrefab != null)
        {
            cube = Instantiate(cubePrefab, position, Quaternion.identity);
        }
        else
        {
            cube = GameObject.CreatePrimitive(PrimitiveType.Cube);
            cube.transform.position = position;
        }

        cube.name = cubeNamePrefix + "_" + spawnCount.ToString("000");
        cube.transform.localScale = cubeScale;

        Rigidbody rb = cube.GetComponent<Rigidbody>();
        if (rb == null) rb = cube.AddComponent<Rigidbody>();
        rb.mass = cubeMass;
        rb.useGravity = true;
        rb.isKinematic = false;
        rb.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;

        Collider col = cube.GetComponent<Collider>();
        if (col == null) cube.AddComponent<BoxCollider>();

        if (makeCubeBrightGreen)
        {
            Renderer renderer = cube.GetComponent<Renderer>();
            if (renderer != null)
            {
                renderer.material = new Material(Shader.Find("Standard"));
                renderer.material.color = Color.green;
            }
        }

        return cube;
    }

    private void Log(string msg)
    {
        if (logDebug)
        {
            Debug.Log("[SO101-CubeLite] " + msg);
        }
    }
}
