using System;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;

/// <summary>
/// Acceptance-only tool for wildbot_team S12 (ground truth, decision D12): never sent to ROS.
///
/// Added automatically to any scene that has a StudentCameraBridge. In Play mode, F10 appends the
/// true position of every panda (GameObjects named "Panda_LocalTest*") in the RGBDcamera optical
/// frame (x right, y down, z forward, metres) to Logs/s12_truth.txt in the Unity project folder:
///   S12_TRUTH begin seq=.. unix=..
///   S12_TRUTH camera world_x=.. world_y=.. world_z=.. fwd_x=.. fwd_z=..
///   S12_TRUTH name=.. x=.. y=.. z=.. size_x=.. size_y=.. size_z=.. world_x=.. world_y=.. world_z=..
///   S12_TRUTH end
/// The position is the centre of the union of the panda's Renderer bounds (its collider is only
/// the base); size_* are that box's world-axis sizes. Compare with tools/s12_localize_check.py.
/// S13: world_* is the same centre in Unity world coordinates, and the camera line gives the
/// RGBDcamera world position and its forward direction on the ground plane (x, z, normalised),
/// so tools/s13_trial_check.py can tell whether a panda was carried home.
/// Delete this file (or disable the component) when not validating.
/// </summary>
public class StudentTargetProbe : MonoBehaviour
{
    private const string NamePrefix = "Panda_LocalTest";
    private const KeyCode ProbeKey = KeyCode.F10;

    private Camera carCamera;
    private string outPath;
    private int seq;
    private string banner = "";
    private float bannerUntil;
    private GUIStyle bannerStyle;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    private static void Attach()
    {
        StudentCameraBridge bridge = UnityEngine.Object.FindFirstObjectByType<StudentCameraBridge>();
        if (bridge != null && bridge.GetComponent<StudentTargetProbe>() == null)
            bridge.gameObject.AddComponent<StudentTargetProbe>();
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
        outPath = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "Logs", "s12_truth.txt"));
        if (carCamera == null)
            Debug.LogWarning("S12_TRUTH: RGBDcamera not found, F10 disabled");
        else
            Debug.Log($"S12_TRUTH ready: press F10 to append panda positions to {outPath}");
    }

    private void Update()
    {
        if (carCamera != null && Input.GetKeyDown(ProbeKey))
            Probe();
    }

    // On-screen feedback for F10 (the Console is easy to miss while driving).
    private void OnGUI()
    {
        if (Time.realtimeSinceStartup > bannerUntil)
            return;
        if (bannerStyle == null)
            bannerStyle = new GUIStyle(GUI.skin.box) { fontSize = 22, alignment = TextAnchor.MiddleCenter };
        GUI.Box(new Rect(10, 10, 520, 44), banner, bannerStyle);
    }

    private static string F(float value)
    {
        return value.ToString("F4", CultureInfo.InvariantCulture);
    }

    private void Probe()
    {
        Transform cam = carCamera.transform;
        seq++;
        long unix = DateTimeOffset.UtcNow.ToUnixTimeSeconds();
        var text = new StringBuilder();
        text.Append($"S12_TRUTH begin seq={seq} unix={unix}\n");
        // Camera pose for S13 (car start/end position); forward projected onto the ground plane.
        Vector3 fwd = new Vector3(cam.forward.x, 0f, cam.forward.z);
        if (fwd.sqrMagnitude > 1e-8f)
            fwd.Normalize();
        text.Append($"S12_TRUTH camera world_x={F(cam.position.x)} world_y={F(cam.position.y)} " +
                    $"world_z={F(cam.position.z)} fwd_x={F(fwd.x)} fwd_z={F(fwd.z)}\n");
        int count = 0;
        foreach (GameObject obj in UnityEngine.Object.FindObjectsByType<GameObject>(FindObjectsSortMode.None))
        {
            if (!obj.activeInHierarchy || !obj.name.StartsWith(NamePrefix, StringComparison.Ordinal))
                continue;
            // Skip children whose parent is also a panda root (only the outermost object counts).
            Transform parent = obj.transform.parent;
            if (parent != null && parent.name.StartsWith(NamePrefix, StringComparison.Ordinal))
                continue;
            Renderer[] renderers = obj.GetComponentsInChildren<Renderer>(false);
            if (renderers.Length == 0)
                continue;
            Bounds bounds = renderers[0].bounds;
            for (int i = 1; i < renderers.Length; i++)
                bounds.Encapsulate(renderers[i].bounds);
            // Dot products with the camera axes (not InverseTransformPoint: parent scale must not leak in).
            Vector3 d = bounds.center - cam.position;
            float x = Vector3.Dot(d, cam.right);
            float y = -Vector3.Dot(d, cam.up);   // optical y points down
            float z = Vector3.Dot(d, cam.forward);
            text.Append($"S12_TRUTH name={obj.name} x={F(x)} y={F(y)} z={F(z)} " +
                        $"size_x={F(bounds.size.x)} size_y={F(bounds.size.y)} size_z={F(bounds.size.z)} " +
                        $"world_x={F(bounds.center.x)} world_y={F(bounds.center.y)} world_z={F(bounds.center.z)}\n");
            count++;
        }
        text.Append("S12_TRUTH end\n");
        Directory.CreateDirectory(Path.GetDirectoryName(outPath));
        File.AppendAllText(outPath, text.ToString(), new UTF8Encoding(false));
        Debug.Log($"S12_TRUTH seq={seq}: {count} panda(s) written to {outPath}");
        banner = $"S12 F10 #{seq}: {count} pandas saved - keep still 3 s";
        bannerUntil = Time.realtimeSinceStartup + 3f;
    }
}
