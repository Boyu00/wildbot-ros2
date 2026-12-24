using System;
using System.Threading;
using Unity.Collections;
using UnityEngine;
using UnityEngine.Experimental.Rendering;
using UnityEngine.Rendering;
using WebSocketSharp;

/// <summary>
/// Front RGB + aligned depth capture for the isolated student test scene (wildbot_team S01, S16).
///
/// On each {"op":"request","topic":"/student/camera/image"} from port 9091 it renders the colour
/// camera (RGBDcamera) and the depth camera (its child "depth_camera", forced to the same pose,
/// field of view and resolution), reads both back with AsyncGPUReadback so the main thread never
/// waits for the GPU, and encodes on a worker thread:
///   format/width/height/data              JPEG colour image (unchanged from S01)
///   depthFormat/depthWidth/depthHeight/depthData  16-bit grayscale PNG, millimetres along the
///                                         optical axis (z), 0 = nothing hit within the far plane
/// Depth uses the project's Hidden/UberReplacement shader in mode 5 (physical z depth in metres).
/// Noise and the valid range of the real camera are added by UnityBridgeNode, not here.
/// </summary>
public class StudentCameraBridge : MonoBehaviour
{
    private const string ImageTopic = "/student/camera/image";
    private const int PhysicalDepthMode = 5;

    // Camera pose measured on the real car (E01): origin = ground under the middle of the four wheels.
    // unity_bridge_sim.yaml publishes the same numbers as TF (tests/test_sim_camera_pose.py).
    private const float RealForwardM = 0.1025f;
    private const float RealLeftM = 0.020f;
    private const float RealHeightM = 0.250f;
    private const float RealPitchDeg = 25.3f;   // positive = looking down
    // Where the course scenes put RGBDcamera (24 deg tilt - 8 deg support, both task scenes).
    // Real depth camera: 1280x800, fy 953.52 px (about 68 x 46 deg). Colour intrinsics are unknown.
    private const float RealVerticalFovDeg = 45.5f;
    private const int RealImageWidth = 640;
    private const int RealImageHeight = 400;
    private const float SceneForwardM = 0.1235f;
    private const float SceneLeftM = 0.0011f;
    private const float SceneHeightM = 0.2926f;

    [SerializeField] private Camera carCamera;
    [SerializeField] private Camera depthCamera;
    [SerializeField] private Shader depthShader;
    [SerializeField] private string url = "ws://127.0.0.1:9091";
    [SerializeField] private int width = 640;
    [SerializeField] private int height = 480;
    [SerializeField] private int jpegQuality = 75;
    [SerializeField] private bool sendDepth = true; // can be toggled during Play
    [SerializeField] private float captureTimeoutSeconds = 2f;

    private WebSocket socket;
    private readonly object requestLock = new object();
    private bool captureRequested;
    private float nextConnectTime;
    private volatile bool connecting;
    private volatile bool destroyed;

    private RenderTexture colorTarget;
    private RenderTexture depthTarget;
    private CommandBuffer depthModeCommands;
    private bool depthReady;
    private float captureStartTime;
    // Incremented per capture so callbacks of an abandoned (timed-out) capture are ignored.
    private volatile int captureId;
    // One capture in flight at a time; cleared when the message has been sent (or dropped).
    private volatile bool captureBusy;
    private byte[] pendingColor;
    private float[] pendingDepth;
    private int pendingReadbacks;
    private bool pendingFailed;

    [Serializable]
    private class BridgeMessage
    {
        public string op;
        public string topic;
    }

    [Serializable]
    private class ImageMessage
    {
        public string op = "publish";
        public string topic = ImageTopic;
        public ImageData msg;
    }

    [Serializable]
    private class ImageData
    {
        public string format = "jpeg";
        public int width;
        public int height;
        public string data;
        public string depthFormat;
        public int depthWidth;
        public int depthHeight;
        public string depthData;
    }

    private void Awake()
    {
        if (carCamera == null)
        {
            foreach (Camera candidate in GetComponentsInChildren<Camera>(true))
            {
                if (candidate.name == "RGBDcamera")
                {
                    carCamera = candidate;
                    break;
                }
            }
        }
        if (carCamera == null)
        {
            Debug.LogError("Student camera bridge could not find RGBDcamera.");
            return;
        }
        if (!SystemInfo.supportsAsyncGPUReadback)
        {
            Debug.LogError("Student camera bridge: AsyncGPUReadback is not supported on this graphics API; " +
                           "no images will be sent.");
            carCamera = null;
            return;
        }
        PlaceCameraLikeRealCar();
        width = RealImageWidth;
        height = RealImageHeight;
        carCamera.fieldOfView = RealVerticalFovDeg;
        colorTarget = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32);
        colorTarget.Create();
        depthReady = SetupDepthCamera();
    }

    // Moves RGBDcamera by the difference between the scene pose and the real car (no scene file edits).
    // The car is level when Awake runs, so world up is the car's up.
    private void PlaceCameraLikeRealCar()
    {
        Transform t = carCamera.transform;
        Vector3 forward = Vector3.ProjectOnPlane(t.forward, Vector3.up).normalized;
        Vector3 right = Vector3.Cross(Vector3.up, forward);
        t.position += forward * (RealForwardM - SceneForwardM)
                      - right * (RealLeftM - SceneLeftM)
                      + Vector3.up * (RealHeightM - SceneHeightM);
        t.rotation = Quaternion.LookRotation(forward, Vector3.up) * Quaternion.Euler(RealPitchDeg, 0f, 0f);
        Debug.Log("Student camera bridge: RGBDcamera moved to the real car pose (pitch " + RealPitchDeg +
                  " deg, height " + RealHeightM + " m, forward " + RealForwardM + " m, left " + RealLeftM + " m)");
    }

    private bool SetupDepthCamera()
    {
        if (depthCamera == null)
        {
            foreach (Camera candidate in carCamera.GetComponentsInChildren<Camera>(true))
            {
                if (candidate.name == "depth_camera")
                {
                    depthCamera = candidate;
                    break;
                }
            }
        }
        if (depthShader == null)
            depthShader = Shader.Find("Hidden/UberReplacement");
        if (depthCamera == null || depthShader == null)
        {
            Debug.LogError("Student camera bridge: depth_camera under RGBDcamera or Hidden/UberReplacement " +
                           "shader not found; depth will not be sent.");
            return false;
        }

        // Aligned depth: same pose, field of view, clip planes and resolution as the colour camera.
        Transform t = depthCamera.transform;
        if (t.parent != carCamera.transform)
            t.SetParent(carCamera.transform, false);
        t.localPosition = Vector3.zero;
        t.localRotation = Quaternion.identity;
        t.localScale = Vector3.one;
        depthCamera.enabled = false; // rendered on request only
        depthCamera.fieldOfView = carCamera.fieldOfView;
        depthCamera.nearClipPlane = carCamera.nearClipPlane;
        depthCamera.farClipPlane = carCamera.farClipPlane;
        depthCamera.usePhysicalProperties = false;
        depthCamera.aspect = (float)width / height;
        depthCamera.allowMSAA = false;
        depthCamera.allowHDR = false;
        int mask = carCamera.cullingMask;
        int colorOnly = LayerMask.NameToLayer("ColorRenderOnly");
        int depthOnly = LayerMask.NameToLayer("DepthRenderOnly");
        if (colorOnly >= 0)
            mask &= ~(1 << colorOnly);
        if (depthOnly >= 0)
            mask |= 1 << depthOnly;
        depthCamera.cullingMask = mask;
        depthCamera.clearFlags = CameraClearFlags.SolidColor;
        depthCamera.backgroundColor = Color.black; // nothing hit = 0
        // _OutputMode is a global; set it right before this camera draws (forward rendering) so
        // another camera using the same shader with another mode cannot leak into the depth image.
        depthModeCommands = new CommandBuffer { name = "StudentDepthMode" };
        depthModeCommands.SetGlobalFloat("_OutputMode", PhysicalDepthMode);
        depthCamera.AddCommandBuffer(CameraEvent.BeforeForwardOpaque, depthModeCommands);
        depthCamera.SetReplacementShader(depthShader, "");

        depthTarget = new RenderTexture(width, height, 24, RenderTextureFormat.RFloat);
        depthTarget.Create();
        depthCamera.targetTexture = depthTarget;
        Debug.Log("Student camera bridge: aligned depth enabled (" + width + "x" + height +
                  ", FOV " + depthCamera.fieldOfView + ", far " + depthCamera.farClipPlane + " m)");
        return true;
    }

    private void Update()
    {
        if (carCamera == null)
            return;

        if (!connecting && (socket == null || socket.ReadyState != WebSocketState.Open) &&
            Time.unscaledTime >= nextConnectTime)
            Connect();

        if (captureBusy && Time.unscaledTime - captureStartTime > captureTimeoutSeconds)
        {
            Debug.LogWarning("Student camera capture timed out; starting over.");
            captureId++;
            captureBusy = false;
        }
        if (captureBusy || socket == null || socket.ReadyState != WebSocketState.Open)
            return;
        bool shouldCapture;
        lock (requestLock)
        {
            shouldCapture = captureRequested;
            captureRequested = false;
        }
        if (shouldCapture)
            StartCapture();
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
                if (message != null && message.op == "request" && message.topic == ImageTopic)
                {
                    lock (requestLock)
                        captureRequested = true;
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
            Debug.Log("Student camera bridge connected to " + address);
        }, () => connecting = false);
    }

    private void StartCapture()
    {
        captureBusy = true;
        captureStartTime = Time.unscaledTime;
        int id = ++captureId;
        pendingColor = null;
        pendingDepth = null;
        pendingFailed = false;
        bool withDepth = depthReady && sendDepth;
        pendingReadbacks = withDepth ? 2 : 1;
        try
        {
            // RGBDcamera also draws to the display, whose aspect differs; force 4:3 only for this render
            // so the image matches the square-pixel intrinsics UnityBridgeNode publishes.
            RenderTexture previous = carCamera.targetTexture;
            carCamera.targetTexture = colorTarget;
            carCamera.aspect = (float)width / height;
            carCamera.Render();
            carCamera.targetTexture = previous;
            carCamera.ResetAspect();
            if (withDepth)
                depthCamera.Render();
        }
        catch (Exception error)
        {
            Debug.LogError("Student camera render failed: " + error.Message);
            captureBusy = false;
            return;
        }

        try
        {
            AsyncGPUReadback.Request(colorTarget, 0, TextureFormat.RGBA32, request =>
            {
                if (id != captureId)
                    return;
                if (request.hasError)
                    pendingFailed = true;
                else
                    pendingColor = request.GetData<byte>().ToArray();
                ReadbackDone();
            });
            if (withDepth)
            {
                AsyncGPUReadback.Request(depthTarget, 0, TextureFormat.RFloat, request =>
                {
                    if (id != captureId)
                        return;
                    if (request.hasError)
                        pendingFailed = true;
                    else
                        pendingDepth = request.GetData<float>().ToArray();
                    ReadbackDone();
                });
            }
        }
        catch (Exception error)
        {
            Debug.LogError("Student camera readback request failed: " + error.Message);
            captureId++;
            captureBusy = false;
        }
    }

    // AsyncGPUReadback callbacks run on the main thread.
    private void ReadbackDone()
    {
        if (--pendingReadbacks > 0)
            return;
        if (pendingFailed || pendingColor == null || destroyed)
        {
            Debug.LogWarning("Student camera readback failed; frame dropped.");
            captureBusy = false;
            return;
        }
        byte[] color = pendingColor;
        float[] depth = pendingDepth;
        int w = width, h = height, quality = jpegQuality;
        WebSocket target = socket;
        int id = captureId;
        ThreadPool.QueueUserWorkItem(_ => EncodeAndSend(id, target, color, depth, w, h, quality));
    }

    // Worker thread: ImageConversion.EncodeArrayTo* is documented as thread safe.
    private void EncodeAndSend(int id, WebSocket target, byte[] color, float[] depth, int w, int h, int quality)
    {
        try
        {
            // Readback rows are bottom-up like Texture2D data; the encoders treat arrays the same
            // way as Texture2D.EncodeTo*, so the files come out top-down without a manual flip.
            byte[] jpg = ImageConversion.EncodeArrayToJPG(color, GraphicsFormat.R8G8B8A8_UNorm,
                                                          (uint)w, (uint)h, 0, quality);
            ImageData data = new ImageData
            {
                width = w,
                height = h,
                data = Convert.ToBase64String(jpg)
            };
            if (depth != null)
            {
                ushort[] millimetres = new ushort[depth.Length];
                for (int i = 0; i < depth.Length; i++)
                {
                    float mm = depth[i] * 1000f;
                    // NaN or <= 0 (background) -> 0; beyond the 16-bit range -> 0 (invalid), not clamped.
                    millimetres[i] = (mm > 0.5f && mm < 65535f) ? (ushort)(mm + 0.5f) : (ushort)0;
                }
                byte[] png = ImageConversion.EncodeArrayToPNG(millimetres, GraphicsFormat.R16_UNorm,
                                                              (uint)w, (uint)h, 0);
                data.depthFormat = "png16";
                data.depthWidth = w;
                data.depthHeight = h;
                data.depthData = Convert.ToBase64String(png);
            }
            if (target != null && target.ReadyState == WebSocketState.Open)
                target.Send(JsonUtility.ToJson(new ImageMessage { msg = data }));
        }
        catch (Exception error)
        {
            Debug.LogError("Student camera encode/send failed: " + error.Message);
        }
        finally
        {
            // A timed-out capture must not clear the flag of the capture that replaced it.
            if (id == captureId)
                captureBusy = false;
        }
    }

    private void OnDestroy()
    {
        destroyed = true;
        if (socket != null)
            socket.Close();
        if (depthCamera != null)
        {
            depthCamera.targetTexture = null;
            if (depthModeCommands != null)
                depthCamera.RemoveCommandBuffer(CameraEvent.BeforeForwardOpaque, depthModeCommands);
        }
        if (depthModeCommands != null)
            depthModeCommands.Release();
        if (colorTarget != null)
            Destroy(colorTarget);
        if (depthTarget != null)
            Destroy(depthTarget);
    }
}
