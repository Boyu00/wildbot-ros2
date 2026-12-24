using System;
using UnityEngine;
using WebSocketSharp;

/// <summary>One-shot horizontal ray scan from the model's laser mount.
/// S15: also reports a simulated body IMU (mean angular velocity and specific force
/// between two scans), measured from the laser mount's motion in FixedUpdate.</summary>
public class StudentLidarBridge : MonoBehaviour
{
    [SerializeField] private Transform laser;
    [SerializeField] private string url = "ws://127.0.0.1:9092";
    [SerializeField] private int rayCount = 180;
    [SerializeField] private float minRange = 0.05f;
    [SerializeField] private float maxRange = 10f;

    private WebSocket socket;
    private readonly object requestLock = new object();
    private bool scanRequested;
    private float nextConnectTime;
    private volatile bool connecting;
    private volatile bool destroyed;

    // S15 IMU: body frame = laser mount corrected to be level (forward, up = world up) at Awake.
    private Quaternion imuMountCorrection = Quaternion.identity;
    private bool imuHasPose;
    private bool imuHasVelocity;
    private Quaternion imuPrevRotation;
    private Vector3 imuPrevPosition;
    private Vector3 imuPrevVelocity;
    private Vector3 imuGyroSum;     // sum of body angular velocity * dt
    private Vector3 imuAccelSum;    // sum of body specific force * dt
    private float imuGyroTime;
    private float imuAccelTime;

    [Serializable]
    private class BridgeMessage
    {
        public string op;
        public string topic;
    }

    [Serializable]
    private class ScanMessage
    {
        public string op = "publish";
        public string topic = "/student/lidar/scan";
        public ScanData msg;
    }

    [Serializable]
    private class ScanData
    {
        public float angleStartDegrees;
        public float angleStepDegrees;
        public float minRange;
        public float maxRange;
        public float[] ranges;
        public bool[] hits;
        // Simulation pose is diagnostic ground truth. The Python scan matcher
        // does not use it to estimate its trajectory or build the map.
        public float scannerX;
        public float scannerZ;
        public float scannerForwardX;
        public float scannerForwardZ;
        public float odomX;
        public float odomZ;
        public float odomForwardX;
        public float odomForwardZ;
        public bool odomAvailable;
        // S15: Unity body axes (x right, y up, z forward, left-handed); the ROS node converts.
        public bool imuAvailable;
        public float imuGyroX;
        public float imuGyroY;
        public float imuGyroZ;
        public float imuAccelX;
        public float imuAccelY;
        public float imuAccelZ;
        public float imuWindowSeconds;
    }

    // Real car (tape measure, docs/platform_notes.md): scan plane relative to the wheel centre and floor.
    private const float RealLaserForwardM = 0.035f;
    private const float RealLaserHeightM = 0.30f;
    // Laser mount pose in the scene files.
    private const float SceneLaserForwardM = 0.084f;
    private const float SceneLaserHeightM = 0.29f;

    private void Awake()
    {
        FindLaser();
        if (laser != null)
        {
            Vector3 forward = Vector3.ProjectOnPlane(laser.forward, Vector3.up);
            if (forward.sqrMagnitude < 0.0001f)
                forward = Vector3.ProjectOnPlane(transform.forward, Vector3.up);
            Quaternion level = Quaternion.LookRotation(forward.normalized, Vector3.up);
            imuMountCorrection = Quaternion.Inverse(laser.rotation) * level;
            laser.position += forward.normalized * (RealLaserForwardM - SceneLaserForwardM)
                              + Vector3.up * (RealLaserHeightM - SceneLaserHeightM);
            Debug.Log("Student LiDAR bridge: laser moved to the real car pose (forward " + RealLaserForwardM +
                      " m, height " + RealLaserHeightM + " m)");
        }
    }

    private void FindLaser()
    {
        if (laser != null)
            return;
        foreach (Transform candidate in GetComponentsInChildren<Transform>(true))
        {
            if (candidate.name == "laser")
            {
                laser = candidate;
                break;
            }
        }
        if (laser == null)
            Debug.LogError("Student LiDAR bridge could not find the laser mount.");
    }

    private void FixedUpdate()
    {
        if (laser == null)
            return;
        float dt = Time.fixedDeltaTime;
        Quaternion body = laser.rotation * imuMountCorrection;
        Vector3 position = laser.position;
        if (imuHasPose && dt > 0f)
        {
            // World-frame rotation over this step, as angle-axis (exact for small angles).
            Quaternion delta = body * Quaternion.Inverse(imuPrevRotation);
            if (delta.w < 0f)
                delta = new Quaternion(-delta.x, -delta.y, -delta.z, -delta.w);
            Vector3 vector = new Vector3(delta.x, delta.y, delta.z);
            float sinHalf = vector.magnitude;
            Vector3 omegaWorld = Vector3.zero;
            if (sinHalf > 1e-7f)
                omegaWorld = vector / sinHalf * (2f * Mathf.Atan2(sinHalf, delta.w) / dt);
            Quaternion toBody = Quaternion.Inverse(body);
            imuGyroSum += toBody * omegaWorld * dt;
            imuGyroTime += dt;

            Vector3 velocity = (position - imuPrevPosition) / dt;
            if (imuHasVelocity)
            {
                Vector3 accelWorld = (velocity - imuPrevVelocity) / dt;
                // Specific force: an accelerometer at rest reads +g upward.
                imuAccelSum += toBody * (accelWorld - Physics.gravity) * dt;
                imuAccelTime += dt;
            }
            imuPrevVelocity = velocity;
            imuHasVelocity = true;
        }
        imuPrevRotation = body;
        imuPrevPosition = position;
        imuHasPose = true;
    }

    private void Update()
    {
        if (laser == null)
            return;
        if (!connecting && (socket == null || socket.ReadyState != WebSocketState.Open) &&
            Time.unscaledTime >= nextConnectTime)
            Connect();

        bool shouldScan;
        lock (requestLock)
        {
            shouldScan = scanRequested;
            scanRequested = false;
        }
        if (shouldScan && socket != null && socket.ReadyState == WebSocketState.Open)
            ScanAndSend();
    }

    private void Connect()
    {
        nextConnectTime = Time.unscaledTime + 3f;
        try
        {
            if (socket != null)
                socket.Close();
        }
        catch (Exception) { }

        WebSocket next = new WebSocket(url);
        next.OnMessage += (_, args) =>
        {
            try
            {
                BridgeMessage message = JsonUtility.FromJson<BridgeMessage>(args.Data);
                if (message != null && message.op == "request" &&
                    message.topic == "/student/lidar/scan")
                {
                    lock (requestLock)
                        scanRequested = true;
                }
            }
            catch (Exception) { }
        };
        socket = next;
        connecting = true;
        string address = url;
        BackgroundSocketConnect.Start(next, () =>
        {
            if (destroyed) { next.Close(); return; }
            Debug.Log("Student LiDAR bridge connected to " + address);
        }, () => connecting = false);
    }

    private void ScanAndSend()
    {
        StandaloneCarKeyboardControl controller = GetComponent<StandaloneCarKeyboardControl>();
        int count = Mathf.Max(1, rayCount);
        float minimum = Mathf.Max(0f, minRange);
        float maximum = Mathf.Max(minimum + 0.01f, maxRange);
        float[] ranges = new float[count];
        bool[] hits = new bool[count];
        float step = 360f / count;
        Vector3 planarForward = Vector3.ProjectOnPlane(laser.forward, Vector3.up);
        if (planarForward.sqrMagnitude < 0.0001f)
            planarForward = Vector3.ProjectOnPlane(transform.forward, Vector3.up);
        planarForward.Normalize();
        bool odomAvailable = controller != null && controller.PhysicalRootTransform != null;
        Vector3 odomScanner = Vector3.zero;
        Vector3 odomForward = Vector3.forward;
        if (odomAvailable)
        {
            Transform root = controller.PhysicalRootTransform;
            Vector3 localScanner = root.InverseTransformPoint(laser.position);
            Vector3 localForward = root.InverseTransformDirection(planarForward);
            odomScanner = controller.OdometryPosition + controller.OdometryRotation * localScanner;
            odomForward = controller.OdometryRotation * localForward;
        }

        for (int index = 0; index < count; index++)
        {
            Vector3 direction = Quaternion.Euler(0f, -180f + index * step, 0f) * planarForward;
            Vector3 origin = laser.position + direction * minimum;
            float nearest = maximum;
            foreach (RaycastHit hit in Physics.RaycastAll(origin, direction, maximum - minimum,
                                                             ~0, QueryTriggerInteraction.Ignore))
            {
                if (hit.collider.transform.IsChildOf(transform))
                    continue;
                float distance = hit.distance + minimum;
                if (distance < nearest)
                {
                    nearest = distance;
                    hits[index] = true;
                }
            }
            ranges[index] = nearest;
        }

        bool imuAvailable = imuGyroTime > 0f && imuAccelTime > 0f;
        Vector3 imuGyro = imuAvailable ? imuGyroSum / imuGyroTime : Vector3.zero;
        Vector3 imuAccel = imuAvailable ? imuAccelSum / imuAccelTime : Vector3.zero;
        float imuWindow = imuGyroTime;
        imuGyroSum = Vector3.zero;
        imuAccelSum = Vector3.zero;
        imuGyroTime = 0f;
        imuAccelTime = 0f;

        ScanMessage message = new ScanMessage
        {
            msg = new ScanData
            {
                angleStartDegrees = -180f,
                angleStepDegrees = step,
                minRange = minimum,
                maxRange = maximum,
                ranges = ranges,
                hits = hits,
                scannerX = laser.position.x,
                scannerZ = laser.position.z,
                scannerForwardX = planarForward.x,
                scannerForwardZ = planarForward.z,
                odomX = odomScanner.x,
                odomZ = odomScanner.z,
                odomForwardX = odomForward.x,
                odomForwardZ = odomForward.z,
                odomAvailable = odomAvailable,
                imuAvailable = imuAvailable,
                imuGyroX = imuGyro.x,
                imuGyroY = imuGyro.y,
                imuGyroZ = imuGyro.z,
                imuAccelX = imuAccel.x,
                imuAccelY = imuAccel.y,
                imuAccelZ = imuAccel.z,
                imuWindowSeconds = imuWindow
            }
        };
        try
        {
            socket.Send(JsonUtility.ToJson(message));
            Debug.Log("Student LiDAR scan sent: " + count + " rays");
        }
        catch (Exception error)
        {
            Debug.LogError("Student LiDAR scan failed: " + error.Message);
        }
    }

    private void OnDestroy()
    {
        destroyed = true;
        if (socket != null)
            socket.Close();
    }
}
