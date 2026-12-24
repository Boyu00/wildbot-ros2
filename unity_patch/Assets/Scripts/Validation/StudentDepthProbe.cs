using System.Text;
using UnityEngine;

/// <summary>
/// Acceptance-only tool for wildbot_team S16 (ground truth, decision D12): never sent to ROS.
///
/// Added automatically to any scene that has a StudentCameraBridge. In Play mode:
///   - every 10 s logs the average frame rate: "S16_FPS avg=.. frames=.. window_s=.."
///   - F9 logs the true depth (z along the optical axis, metres) of the 10 probe pixels of the
///     640x400 image, ray-cast from RGBDcamera:  "S16_PROBE u=.. v=.. z_true_m=.."
///     (v counts from the top row, like the ROS image). Compare with tools/s16_depth_check.py.
/// Delete this file (or disable the component) when not validating.
/// </summary>
public class StudentDepthProbe : MonoBehaviour
{
    // (u, v) pixels of the 640x400 image, top-left origin; spread over the lower 2/3 where the
    // floor, platform and targets usually are.
    private static readonly Vector2Int[] Pixels =
    {
        new Vector2Int(80, 170), new Vector2Int(240, 170), new Vector2Int(400, 170), new Vector2Int(560, 170),
        new Vector2Int(160, 250), new Vector2Int(320, 250), new Vector2Int(480, 250),
        new Vector2Int(80, 350), new Vector2Int(320, 350), new Vector2Int(560, 350),
    };
    private const int ImageWidth = 640;
    private const int ImageHeight = 400;

    private Camera carCamera;
    private float windowStart;
    private int frames;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    private static void Attach()
    {
        StudentCameraBridge bridge = Object.FindFirstObjectByType<StudentCameraBridge>();
        if (bridge != null && bridge.GetComponent<StudentDepthProbe>() == null)
            bridge.gameObject.AddComponent<StudentDepthProbe>();
    }

    private void Start()
    {
        foreach (Camera candidate in GetComponentsInChildren<Camera>(true))
        {
            if (candidate.name == "RGBDcamera")
            {
                carCamera = candidate;
                break;
            }
        }
        windowStart = Time.realtimeSinceStartup;
    }

    private void Update()
    {
        frames++;
        float elapsed = Time.realtimeSinceStartup - windowStart;
        if (elapsed >= 10f)
        {
            Debug.Log($"S16_FPS avg={frames / elapsed:F1} frames={frames} window_s={elapsed:F1}");
            frames = 0;
            windowStart = Time.realtimeSinceStartup;
        }
        if (carCamera != null && Input.GetKeyDown(KeyCode.F9))
            Probe();
    }

    // Same layers as the depth camera in StudentCameraBridge.SetupDepthCamera.
    private int DepthMask()
    {
        int mask = carCamera.cullingMask;
        int colorOnly = LayerMask.NameToLayer("ColorRenderOnly");
        int depthOnly = LayerMask.NameToLayer("DepthRenderOnly");
        if (colorOnly >= 0)
            mask &= ~(1 << colorOnly);
        if (depthOnly >= 0)
            mask |= 1 << depthOnly;
        return mask;
    }

    private void Probe()
    {
        // Same projection as the published image: 4:3, vertical FOV of RGBDcamera.
        carCamera.aspect = (float)ImageWidth / ImageHeight;
        Transform t = carCamera.transform;
        var log = new StringBuilder("S16_PROBE begin\n");
        foreach (Vector2Int p in Pixels)
        {
            // Pixel centre -> viewport (origin bottom-left).
            Vector3 viewport = new Vector3((p.x + 0.5f) / ImageWidth, 1f - (p.y + 0.5f) / ImageHeight, 0f);
            Ray ray = carCamera.ViewportPointToRay(viewport);
            string z = "none";
            // Ray casts hit colliders while the depth image is drawn from meshes; pick probe pixels on
            // surfaces whose collider matches the mesh (floor, walls, platform).
            if (Physics.Raycast(ray, out RaycastHit hit, carCamera.farClipPlane, DepthMask(),
                                QueryTriggerInteraction.Ignore))
                z = Vector3.Dot(hit.point - t.position, t.forward).ToString("F4");
            log.AppendLine($"S16_PROBE u={p.x} v={p.y} z_true_m={z}");
        }
        carCamera.ResetAspect();
        log.Append("S16_PROBE end");
        Debug.Log(log.ToString());
    }
}
