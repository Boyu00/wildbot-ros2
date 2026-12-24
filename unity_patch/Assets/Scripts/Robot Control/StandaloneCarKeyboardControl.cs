using UnityEngine;

/// <summary>
/// Minimal local-only controller for the Racing2026 smoke-test scene.
/// It intentionally does not require ROS Bridge.
/// </summary>
public class StandaloneCarKeyboardControl : MonoBehaviour
{
    [SerializeField] private float linearSpeed = 1.0f;
    [SerializeField] private float keyboardForwardScale = 0.5f;
    [SerializeField] private float angularSpeed = 1.5f;
    [SerializeField] private float slowKeyboardFactor = 0.5f;
    [HideInInspector] public Vector3 initialPosition;
    [SerializeField] private float initialYawDegrees;
    [SerializeField] private bool forwardIsLocalPositiveZ;

    private ArticulationBody rootBody;
    private readonly System.Collections.Generic.List<Transform> wheelTransforms = new System.Collections.Generic.List<Transform>();
    private float forwardInput;
    private float turnInput;
    private bool keyboardPivot;
    private float remoteForward;
    private float remoteTurn;
    private float lastRemoteCommandTime = -100f;
    private Vector3 odometryPosition;
    private Vector3 previousRootPosition;
    private Quaternion odometryRotation = Quaternion.identity;
    [SerializeField] private float remoteTimeoutSeconds = 0.5f;

    public Transform PhysicalRootTransform => rootBody != null ? rootBody.transform : null;
    public Vector3 OdometryPosition => odometryPosition;
    public Quaternion OdometryRotation => odometryRotation;
    public Quaternion InitialRotation => Quaternion.Euler(0f, initialYawDegrees, 0f);

    public void ConfigureRearFacingStart(Vector3 position)
    {
        initialPosition = position;
        initialYawDegrees = 180f;
        forwardIsLocalPositiveZ = true;
    }

    private void Awake()
    {
        foreach (ArticulationBody body in GetComponentsInChildren<ArticulationBody>(true))
        {
            if (body.isRoot)
            {
                rootBody = body;
                break;
            }
        }

        if (rootBody != null)
        {
            foreach (ArticulationBody body in rootBody.GetComponentsInChildren<ArticulationBody>(true))
                if (body != rootBody && body.name.ToLower().Contains("wheel"))
                    wheelTransforms.Add(body.transform);
            Debug.Log("WildBot: pivot uses " + wheelTransforms.Count + " wheel bodies ("
                      + string.Join(", ", wheelTransforms.ConvertAll(t => t.name)) + ")");
        }
        if (rootBody == null)
            Debug.LogError("Standalone car controller could not find the root ArticulationBody.");
    }

    // WildBot patch: spin around the center of the wheels (like the real skid-steer car),
    // not around the root object origin, which sits about 0.35 m away from it.
    private bool pivotReady;
    private Vector3 pivotLocal;   // wheel center expressed in the root transform's local frame

    private Vector3 PivotCenter()
    {
        if (wheelTransforms.Count < 4)
            return rootBody.worldCenterOfMass;
        if (!pivotReady)
        {
            // Wheel object origins can sit at the car origin, so use the wheel meshes' bounds.
            Vector3 sum = Vector3.zero;
            foreach (Transform wheel in wheelTransforms)
            {
                Renderer[] renderers = wheel.GetComponentsInChildren<Renderer>(true);
                if (renderers.Length == 0)
                {
                    sum += wheel.position;
                    continue;
                }
                Bounds bounds = renderers[0].bounds;
                for (int i = 1; i < renderers.Length; i++)
                    bounds.Encapsulate(renderers[i].bounds);
                sum += bounds.center;
            }
            pivotLocal = rootBody.transform.InverseTransformPoint(sum / wheelTransforms.Count);
            pivotReady = true;
            Debug.Log("WildBot: wheel center in root-local coordinates = " + pivotLocal.ToString("F3")
                      + ", distance from root origin = " + pivotLocal.magnitude.ToString("F3") + " m");
        }
        return rootBody.transform.TransformPoint(pivotLocal);
    }

    private void Update()
    {
        forwardInput = 0f;
        turnInput = 0f;

        if (Input.GetKey(KeyCode.I)) forwardInput += keyboardForwardScale;
        if (Input.GetKey(KeyCode.K)) forwardInput -= keyboardForwardScale;
        if (Input.GetKey(KeyCode.J)) turnInput -= 1f;
        if (Input.GetKey(KeyCode.L)) turnInput += 1f;
        if (Input.GetKey(KeyCode.LeftShift) || Input.GetKey(KeyCode.RightShift))
        {
            float factor = Mathf.Clamp01(slowKeyboardFactor);
            forwardInput *= factor;
            turnInput *= factor;
        }

        keyboardPivot = !Mathf.Approximately(turnInput, 0f);
        if (keyboardPivot)
            forwardInput = 0f;

        if (!keyboardPivot && Time.time - lastRemoteCommandTime < remoteTimeoutSeconds)
        {
            forwardInput = remoteForward;
            turnInput = remoteTurn;
        }
    }

    public void SetRemoteDrive(float forward, float turn)
    {
        remoteForward = Mathf.Clamp(forward, -1f, 1f);
        remoteTurn = Mathf.Clamp(turn, -1f, 1f);
        lastRemoteCommandTime = Time.time;
    }

    private void Start()
    {
        if (rootBody != null)
        {
            Quaternion startRotation = Quaternion.Euler(0f, initialYawDegrees, 0f);
            rootBody.TeleportRoot(initialPosition, startRotation);
            odometryPosition = initialPosition;
            previousRootPosition = initialPosition;
            odometryRotation = startRotation;
            Debug.Log("Standalone car controls loaded: J/L pivots around the body center.");
        }
    }

    private void FixedUpdate()
    {
        if (rootBody == null)
            return;

        // WildBot patch: accumulate the displacement the car actually made since the last step.
        // Integrating velocity, or adding the teleport offset of a turn, keeps counting when the
        // car is caught on a collider and physics pushes it back (measured: 0.10-0.15 m per 3 s).
        Vector3 rootPosition = rootBody.transform.position;
        odometryPosition += rootPosition - previousRootPosition;
        previousRootPosition = rootPosition;
        float verticalVelocity = Vector3.Dot(rootBody.velocity, Vector3.up);
        if (keyboardPivot)
        {
            float yawDegrees = turnInput * angularSpeed * Mathf.Rad2Deg
                               * Time.fixedDeltaTime;
            Quaternion delta = Quaternion.AngleAxis(yawDegrees, Vector3.up);
            odometryRotation = delta * odometryRotation;
            Vector3 center = PivotCenter();
            Vector3 position = center + delta * (rootBody.transform.position - center);
            Quaternion rotation = delta * rootBody.transform.rotation;
            rootBody.TeleportRoot(position, rotation);
            rootBody.velocity = Vector3.up * verticalVelocity;
            rootBody.angularVelocity = Vector3.zero;
            return;
        }

        if (!Mathf.Approximately(turnInput, 0f))
        {
            // WildBot patch: ROS turn commands pivot around the wheel center like the keyboard,
            // and the sign is not flipped when reversing, like the real diff-drive car.
            float yawDegrees = turnInput * angularSpeed * Mathf.Rad2Deg * Time.fixedDeltaTime;
            Quaternion delta = Quaternion.AngleAxis(yawDegrees, Vector3.up);
            odometryRotation = delta * odometryRotation;
            Vector3 center = PivotCenter();
            Vector3 position = center + delta * (rootBody.transform.position - center);
            rootBody.TeleportRoot(position, delta * rootBody.transform.rotation);
        }

        // The rear-mounted camera and gripper face local +Z in the task scenes.
        float forwardSign = forwardIsLocalPositiveZ ? 1f : -1f;
        rootBody.velocity = rootBody.transform.forward * (forwardSign * forwardInput * linearSpeed)
                            + Vector3.up * verticalVelocity;
        rootBody.angularVelocity = Vector3.zero;
    }
}
