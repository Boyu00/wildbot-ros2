using System;
using UnityEngine;
using WebSocketSharp;

/// <summary>Local test bridge: Python ROS 2 /wheel_speed -> rosbridge -> car controller.</summary>
public class StudentWheelRosbridge : MonoBehaviour
{
    [SerializeField] private StandaloneCarKeyboardControl controller;
    [SerializeField] private string url = "ws://127.0.0.1:9090";
    [SerializeField] private float fullScaleWheelSpeed = 500f;
    private WebSocket socket;
    private readonly object messageLock = new object();
    private string pendingMessage;
    private float nextConnectTime;
    private bool loggedFirstCommand;
    private volatile bool connecting;
    private volatile bool destroyed;

    [Serializable]
    private class WheelMessage
    {
        public string topic;
        public WheelData msg;
    }

    [Serializable]
    private class WheelData
    {
        public float[] data;
    }

    private void Awake()
    {
        if (controller == null)
            controller = GetComponent<StandaloneCarKeyboardControl>();
    }

    private void Update()
    {
        if (!connecting && (socket == null || socket.ReadyState != WebSocketState.Open) &&
            Time.unscaledTime >= nextConnectTime)
            Connect();

        string json = null;
        lock (messageLock)
        {
            json = pendingMessage;
            pendingMessage = null;
        }
        if (json == null || controller == null || fullScaleWheelSpeed <= 0f)
            return;

        WheelMessage message;
        try { message = JsonUtility.FromJson<WheelMessage>(json); }
        catch (Exception) { return; }
        if (message == null || message.topic != "/wheel_speed" ||
            message.msg == null || message.msg.data == null ||
            message.msg.data.Length != 4)
            return;

        float[] speeds = message.msg.data;
        float left = (speeds[0] + speeds[2]) * 0.5f / fullScaleWheelSpeed;
        float right = (speeds[1] + speeds[3]) * 0.5f / fullScaleWheelSpeed;
        if (!loggedFirstCommand)
        {
            Debug.Log("Student wheel command received: " + speeds[0] + ", " + speeds[1]);
            loggedFirstCommand = true;
        }
        controller.SetRemoteDrive((left + right) * 0.5f, (left - right) * 0.5f);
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
            lock (messageLock)
                pendingMessage = args.Data;
        };
        socket = next;
        connecting = true;
        string address = url;
        BackgroundSocketConnect.Start(next, () =>
        {
            if (destroyed) { next.Close(); return; }
            next.Send("{\"op\":\"subscribe\",\"topic\":\"/wheel_speed\",\"type\":\"std_msgs/msg/Float32MultiArray\"}");
            Debug.Log("Student wheel bridge connected to " + address);
        }, () => connecting = false);
    }

    private void OnDestroy()
    {
        destroyed = true;
        if (socket != null)
            socket.Close();
    }
}
