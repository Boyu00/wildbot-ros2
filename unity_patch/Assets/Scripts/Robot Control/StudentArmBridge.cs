using System;
using UnityEngine;
using WebSocketSharp;

/// <summary>Local arm joint probe and three-input pose control, separate from ROS 2.</summary>
public class StudentArmBridge : MonoBehaviour
{
    [SerializeField] private StandaloneArmMotorControl controller;
    [SerializeField] private string url = "ws://127.0.0.1:9093";
    [SerializeField] private float observationSeconds = 2f;

    private WebSocket socket;
    private readonly object requestLock = new object();
    private ArmRequest pendingRequest;
    private float nextConnectTime;
    private volatile bool connecting;
    private volatile bool destroyed;
    private bool observing;
    private bool controlMode;
    private int jointIndex;
    private string jointName;
    private float beforeAngle;
    private float targetAngle;
    private float previousTargetAngle;
    private float observationDeadline;
    private readonly int[] controlIndices = new int[4];
    private readonly string[] controlNames = new string[4];
    private readonly float[] controlBefore = new float[4];
    private readonly float[] controlTargets = new float[4];

    [Serializable]
    private class ArmRequest
    {
        public string op;
        public string topic;
        public ArmCommand msg;
    }

    [Serializable]
    private class ArmCommand
    {
        public int index;
        public float offsetDegrees;
        public float axis1;
        public float axis2;
        public float gripper;
    }

    [Serializable]
    private class ArmResult
    {
        public string op = "publish";
        public string topic = "/student/arm/result";
        public ArmState msg;
    }

    [Serializable]
    private class ArmState
    {
        public int jointCount;
        public int index;
        public string jointName;
        public float beforeAngleDegrees;
        public float targetAngleDegrees;
        public float afterAngleDegrees;
    }

    [Serializable]
    private class ControlResult
    {
        public string op = "publish";
        public string topic = "/student/arm/control_result";
        public ControlState msg;
    }

    [Serializable]
    private class ControlState
    {
        public string[] names;
        public float[] beforeDegrees;
        public float[] targetDegrees;
        public float[] afterDegrees;
    }

    private void Awake()
    {
        if (controller == null)
            controller = GetComponent<StandaloneArmMotorControl>();
        if (controller == null)
            Debug.LogError("Student arm bridge could not find StandaloneArmMotorControl.");
    }

    private void Update()
    {
        if (controller == null)
            return;
        if (!connecting && (socket == null || socket.ReadyState != WebSocketState.Open) &&
            Time.unscaledTime >= nextConnectTime)
            Connect();

        if (observing && Time.unscaledTime >= observationDeadline)
        {
            if (controlMode)
                FinishControl();
            else
                FinishProbe();
            return;
        }

        ArmRequest request;
        lock (requestLock)
        {
            request = pendingRequest;
            pendingRequest = null;
        }
        if (!observing && request != null && socket != null &&
            socket.ReadyState == WebSocketState.Open)
        {
            if (request.topic == "/student/arm/control")
                BeginControl(request);
            else
                BeginProbe(request);
        }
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
                ArmRequest request = JsonUtility.FromJson<ArmRequest>(args.Data);
                if (request != null && request.op == "request" &&
                    (request.topic == "/student/arm/probe" ||
                     request.topic == "/student/arm/control") && request.msg != null)
                {
                    lock (requestLock)
                        pendingRequest = request;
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
            Debug.Log("Student arm bridge connected to " + address);
        }, () => connecting = false);
    }

    private void BeginProbe(ArmRequest request)
    {
        controlMode = false;
        jointIndex = request.msg.index;
        float offset = Mathf.Clamp(request.msg.offsetDegrees, -10f, 10f);
        if (!controller.TryGetJointState(jointIndex, out jointName,
                                         out beforeAngle, out previousTargetAngle) ||
            !controller.TrySetJointTargetAngle(jointIndex,
                                               previousTargetAngle + offset,
                                               out targetAngle))
        {
            Debug.LogError("Student arm probe received an invalid joint index: " + jointIndex);
            return;
        }
        observing = true;
        observationDeadline = Time.unscaledTime + Mathf.Max(0.5f, observationSeconds);
        Debug.Log("Student arm probe started: " + jointName + " target " + targetAngle);
    }

    private void BeginControl(ArmRequest request)
    {
        string[] names = {
            "big_U_self_v2_1", "big_U_self_v2__1__1",
            "grap2_v2_1", "grap2_v2_Mirror__1"
        };
        float[] offsets = {
            request.msg.axis1, request.msg.axis2,
            request.msg.gripper, request.msg.gripper
        };
        for (int index = 0; index < names.Length; index++)
        {
            controlIndices[index] = controller.FindJointIndex(names[index]);
            if (controlIndices[index] < 0 ||
                !controller.TryGetJointState(controlIndices[index], out controlNames[index],
                                             out controlBefore[index], out _))
            {
                Debug.LogError("Student arm control could not find joint: " + names[index]);
                return;
            }
        }
        for (int index = 0; index < names.Length; index++)
            controller.TrySetJointOffset(controlIndices[index],
                                         Mathf.Clamp(offsets[index], -150f, 150f),
                                         out controlTargets[index]);
        controlMode = true;
        observing = true;
        observationDeadline = Time.unscaledTime + Mathf.Max(5f, observationSeconds);
        Debug.Log("Student arm control targets set: " + request.msg.axis1 + ", " +
                  request.msg.axis2 + ", " + request.msg.gripper);
    }

    private void FinishControl()
    {
        observing = false;
        float[] after = new float[controlIndices.Length];
        for (int index = 0; index < controlIndices.Length; index++)
        {
            if (!controller.TryGetJointState(controlIndices[index], out _,
                                             out after[index], out _))
                return;
        }
        ControlResult result = new ControlResult
        {
            msg = new ControlState
            {
                names = (string[])controlNames.Clone(),
                beforeDegrees = (float[])controlBefore.Clone(),
                targetDegrees = (float[])controlTargets.Clone(),
                afterDegrees = after
            }
        };
        try
        {
            if (socket != null && socket.ReadyState == WebSocketState.Open)
                socket.Send(JsonUtility.ToJson(result));
            Debug.Log("Student arm control result sent");
        }
        catch (Exception error)
        {
            Debug.LogError("Student arm control failed to send result: " + error.Message);
        }
    }

    private void FinishProbe()
    {
        observing = false;
        float afterAngle;
        string name;
        float currentTarget;
        if (!controller.TryGetJointState(jointIndex, out name, out afterAngle,
                                         out currentTarget))
            return;
        controller.TrySetJointTargetAngle(jointIndex, previousTargetAngle, out _);
        ArmResult result = new ArmResult
        {
            msg = new ArmState
            {
                jointCount = controller.JointCount,
                index = jointIndex,
                jointName = jointName,
                beforeAngleDegrees = beforeAngle,
                targetAngleDegrees = targetAngle,
                afterAngleDegrees = afterAngle
            }
        };
        try
        {
            if (socket != null && socket.ReadyState == WebSocketState.Open)
                socket.Send(JsonUtility.ToJson(result));
            Debug.Log("Student arm probe result: " + jointName + " " + beforeAngle + " -> " + afterAngle);
        }
        catch (Exception error)
        {
            Debug.LogError("Student arm probe failed to send result: " + error.Message);
        }
    }

    private void OnDestroy()
    {
        if (controller != null && observing && !controlMode)
            controller.TrySetJointTargetAngle(jointIndex, previousTargetAngle, out _);
        destroyed = true;
        if (socket != null)
            socket.Close();
    }
}
