using System;
using System.Collections.Generic;
using System.Threading;
using Ballistic.MSS;
using UnityEngine;
using UnityEngine.Serialization;

namespace Ballistics.Demo
{
    public sealed class PlayerShooter : MonoBehaviour
    {
        [Header("Projectile")]
        [FormerlySerializedAs("projectile")]
        [SerializeField] SurfaceProjectile m_Projectile;

        [Header("Playback")]
        [FormerlySerializedAs("instant")]
        [Tooltip("Run all steps before showing the dent.")]
        [SerializeField] bool m_Instant = true;
        [FormerlySerializedAs("slowStepsPerFrame")]
        [SerializeField, Min(1)] int m_SlowStepsPerFrame = 1;
        [FormerlySerializedAs("slowProjectileMaterial")]
        [SerializeField] Material m_SlowProjectileMaterial;

        [Header("Debug")]
        [FormerlySerializedAs("drawSlowLattice")]
        [SerializeField] bool m_DrawSlowLattice = true;
        [Tooltip("Enable Gizmos to see projectile spheres and target contact margins.")]
        [SerializeField] bool m_ShowColliders;
        [FormerlySerializedAs("drawReboundPath")]
        [Tooltip("Also shows the projectile trail during slow playback.")]
        [SerializeField] bool m_DrawReboundPath;

        // stop overlapping shots writing to the same tgt mesh
        readonly HashSet<MeshFilter> m_ActiveTargets = new HashSet<MeshFilter>();
        // latest slow frame for each active tgt
        readonly Dictionary<MeshFilter, SurfaceInstantImpact.VisualFrame> m_VisualFrames =
            new Dictionary<MeshFilter, SurfaceInstantImpact.VisualFrame>();
        PlayerController m_Player;
        readonly List<ShotPath> m_ShotPaths = new List<ShotPath>();
        // cancel shots if the shooter turns off
        CancellationTokenSource m_ShotLifetime;

        sealed class ShotPath
        {
            public readonly List<Vector3> Trail = new List<Vector3>();
            public Vector3[] Rebound;
            public SurfaceInstantImpact.ColliderFrame Colliders;
            public float ExpiresAt = float.PositiveInfinity;
        }

        // temp playback obj and path owned by one shot
        sealed class ShotPreview
        {
            public GameObject Projectile;
            public Mesh ProjectileMesh;
            public ShotPath Path;
        }

        // listen for hits and start a fresh cancel token
        void OnEnable()
        {
            m_Player = GetComponent<PlayerController>();
            m_ShotLifetime = new CancellationTokenSource();
            m_Player.ShotHit += OnShotHit;
        }

        // warm the proj cache before the first shot
        void Start()
        {
            if (m_Projectile == null)
            {
                return;
            }

            try
            {
                m_Projectile.Prepare();
            }
            catch (ArgumentException error)
            {
                Debug.LogWarning("MSS projectile setup: " + error.Message, m_Projectile);
            }
        }

        // stop listening and cancel active shots
        void OnDisable()
        {
            m_Player.ShotHit -= OnShotHit;
            m_ShotLifetime.Cancel();
            m_ShotLifetime.Dispose();
            m_ShotLifetime = null;
            m_ShotPaths.Clear();
        }

        void LateUpdate()
        {
            for (int i = m_ShotPaths.Count - 1; i >= 0; i--)
            {
                if (Time.unscaledTime >= m_ShotPaths[i].ExpiresAt)
                {
                    m_ShotPaths.RemoveAt(i);
                }
            }
        }

        // look up mat, run selected impact mode and apply the result
        async void OnShotHit(Ray ray, RaycastHit hit)
        {
            SurfaceTargetMaterial targetMaterial = hit.collider.GetComponentInParent<SurfaceTargetMaterial>();
            if (targetMaterial == null)
            {
                return;
            }

            if (m_Projectile == null)
            {
                Debug.LogWarning("Assign a scene Surface Projectile to the player shooter.", this);
                return;
            }

            MeshFilter target = FindTargetMesh(targetMaterial, hit);
            if (target == null)
            {
                Debug.LogWarning("MSS target material needs a readable MeshFilter on its object or in its hierarchy.", targetMaterial);
                return;
            }
            if (!m_ActiveTargets.Add(target))
            {
                Debug.Log("MSS target already has an impact running.", target);
                return;
            }

            CancellationToken token = m_ShotLifetime.Token;
            SurfaceInstantImpact.Result result = null;
            ShotPreview preview = new ShotPreview();
            bool slow = !m_Instant;
            bool applied = false;
            try
            {
                Vector3 hitPoint = SurfaceInstantImpact.ResolveSurfaceHit(target, ray, m_Player.ShotRange, hit.point);

                // world entry vel used to scale a rebound
                Vector3 unityVelocity = ray.direction * m_Projectile.UnityEntrySpeed;
                SurfaceInstantImpact.PreparedProjectile prepared = m_Projectile.Prepare();
                SurfaceInstantImpact.Settings settings = m_Projectile.Simulation;
                SurfaceMaterial material = targetMaterial.Material;

                int stepsPerFrame = 0;
                Action<SurfaceInstantImpact.VisualFrame> onFrame = null;
                if (slow)
                {
                    Material previewMaterial = m_SlowProjectileMaterial != null ? m_SlowProjectileMaterial : m_Projectile.PreviewMaterial;
                    stepsPerFrame = Mathf.Max(1, m_SlowStepsPerFrame);
                    onFrame = frame => ShowSlowFrame(target, preview, frame, previewMaterial);
                }

                result = await SurfaceInstantImpact.Simulate(prepared, target, hitPoint,
                    ray.direction, unityVelocity.magnitude, material, settings, stepsPerFrame, onFrame, token, m_ShowColliders);

                if (token.IsCancellationRequested)
                {
                    return;
                }

                SaveShotPath(preview, result);
                if (result.Error != null || !result.TryApply())
                {
                    Debug.LogWarning("MSS impact: " + (result.Error ?? "The target mesh changed before apply."), this);
                    return;
                }

                applied = true;
                SurfaceRuntimeMesh owner = target.GetComponent<SurfaceRuntimeMesh>();
                if (owner == null)
                {
                    owner = target.gameObject.AddComponent<SurfaceRuntimeMesh>();
                }

                owner.TakeOwner(result.DeformedMesh);
                Debug.Log("MSS impact: steps=" + result.Steps + ", totalMs=" + result.TotalMilliseconds +
                    ", solveMs=" + result.SolverMilliseconds + ", collisionMs=" + result.CollisionMilliseconds +
                    ", radius=" + result.TargetRadiusUsed, target);
            }
            catch (OperationCanceledException) when (token.IsCancellationRequested) { }
            catch (Exception error)
            {
                Debug.LogException(error, this);
            }
            finally
            {
                if (!applied && result?.DeformedMesh != null)
                {
                    Destroy(result.DeformedMesh);
                }

                if (preview.Projectile != null)
                {
                    Destroy(preview.Projectile);
                }

                if (preview.ProjectileMesh != null)
                {
                    Destroy(preview.ProjectileMesh);
                }

                if (preview.Path != null)
                {
                    preview.Path.ExpiresAt = Time.unscaledTime + 3f;
                }

                m_VisualFrames.Remove(target);
                m_ActiveTargets.Remove(target);
            }
        }

        // keep one trail and rebound per shot
        ShotPath GetShotPath(ShotPreview preview)
        {
            if (preview.Path == null)
            {
                preview.Path = new ShotPath();
                m_ShotPaths.Add(preview.Path);
            }

            return preview.Path;
        }

        // save the instant collider frame and any final rebound
        void SaveShotPath(ShotPreview preview, SurfaceInstantImpact.Result result)
        {
            if (result.Colliders == null && !result.HasRebound)
            {
                return;
            }

            ShotPath path = GetShotPath(preview);
            path.Colliders = result.Colliders;
            if (result.HasRebound && path.Rebound == null)
            {
                path.Rebound = BuildReboundPath(result.ReboundPosition, result.ReboundVelocity);
            }
        }

        // update the slow shot trail and visible proj
        void ShowSlowFrame(MeshFilter target, ShotPreview preview, SurfaceInstantImpact.VisualFrame frame,
            Material previewMaterial)
        {
            UpdateSlowPath(GetShotPath(preview), frame);

            if (m_DrawSlowLattice || frame.Colliders != null)
            {
                m_VisualFrames[target] = frame;
            }

            if (preview.ProjectileMesh == null)
            {
                preview.Projectile = new GameObject("MSS Projectile Playback");
                preview.ProjectileMesh = new Mesh
                {
                    name = "MSS Projectile Playback",
                    indexFormat = frame.ProjectileNodes.Length > 65535
                        ? UnityEngine.Rendering.IndexFormat.UInt32 : UnityEngine.Rendering.IndexFormat.UInt16
                };
                preview.ProjectileMesh.MarkDynamic();
                preview.ProjectileMesh.vertices = frame.ProjectileNodes;
                preview.ProjectileMesh.triangles = frame.ProjectileTriangles;
                preview.Projectile.AddComponent<MeshFilter>().sharedMesh = preview.ProjectileMesh;
                MeshRenderer renderer = preview.Projectile.AddComponent<MeshRenderer>();
                renderer.sharedMaterial = PreviewMaterialOrDefault(previewMaterial);
                MaterialPropertyBlock tint = new MaterialPropertyBlock();
                Color blue = new Color(0.08f, 0.32f, 1f, 1f);
                tint.SetColor("_BaseColor", blue);
                tint.SetColor("_Color", blue);
                renderer.SetPropertyBlock(tint);
            }
            else
            {
                preview.ProjectileMesh.vertices = frame.ProjectileNodes;
            }
            preview.ProjectileMesh.RecalculateNormals();
            preview.ProjectileMesh.RecalculateBounds();
        }

        static void UpdateSlowPath(ShotPath path, SurfaceInstantImpact.VisualFrame frame)
        {
            // record the proj centre even if the shot never rebounds
            Vector3 centre = Vector3.zero;
            foreach (Vector3 pos in frame.ProjectileNodes)
            {
                centre += pos;
            }

            if (frame.ProjectileNodes.Length > 0)
            {
                path.Trail.Add(centre / frame.ProjectileNodes.Length);
            }

            if (!frame.HasRebound)
            {
                path.Rebound = null; // clear the prediction if contact starts again
            }
            else if (path.Rebound == null)
            {
                path.Rebound = BuildReboundPath(frame.ReboundPosition, frame.ReboundVelocity);
            }
        }

        // use proj mat or the render pipeline default
        static Material PreviewMaterialOrDefault(Material material)
        {
            if (material != null)
            {
                return material;
            }

            UnityEngine.Rendering.RenderPipelineAsset pipeline = UnityEngine.Rendering.GraphicsSettings.currentRenderPipeline;
            return pipeline != null && pipeline.defaultMaterial != null
                ? pipeline.defaultMaterial : Resources.GetBuiltinResource<Material>("Default-Material.mat");
        }

        // draw the slow lattice and saved contact shapes
        void OnDrawGizmos()
        {
            if (!isActiveAndEnabled || (!m_DrawSlowLattice && !m_ShowColliders))
            {
                return;
            }

            Color previous = Gizmos.color;
            foreach (SurfaceInstantImpact.VisualFrame frame in m_VisualFrames.Values)
            {
                if (m_DrawSlowLattice)
                {
                    DrawLattice(frame.ProjectileNodes, frame.ProjectileEdges, Color.red);
                    DrawLattice(frame.TargetNodes, frame.TargetEdges, Color.cyan);
                }

                if (m_ShowColliders)
                {
                    DrawColliders(frame.Colliders);
                }
            }

            if (m_ShowColliders)
            {
                foreach (ShotPath path in m_ShotPaths)
                {
                    DrawColliders(path.Colliders);
                }
            }
            Gizmos.color = previous;
        }

        static void DrawColliders(SurfaceInstantImpact.ColliderFrame frame)
        {
            if (frame == null)
            {
                return;
            }

            Gizmos.color = new Color(1f, 0.55f, 0.1f);
            foreach (Vector3 node in frame.ProjectileNodes)
            {
                Gizmos.DrawWireSphere(node, frame.ProjectileRadius);
            }
            if (frame.TargetMargin <= 0)
            {
                return;
            }

            Gizmos.color = Color.cyan;
            foreach (Vector3 node in frame.TargetNodes)
            {
                Gizmos.DrawWireSphere(node, frame.TargetMargin);
            }
        }

        // draw node pairs as lines
        static void DrawLattice(Vector3[] nodes, int[] edges, Color color)
        {
            Gizmos.color = color;
            for (int i = 0; i < edges.Length; i += 2)
            {
                Gizmos.DrawLine(nodes[edges[i]], nodes[edges[i + 1]]);
            }
        }

        // find a readable render mesh under the marked tgt
        static MeshFilter FindTargetMesh(SurfaceTargetMaterial material, RaycastHit hit)
        {
            for (Transform node = hit.collider.transform; node != null; node = node.parent)
            {
                if (node.TryGetComponent(out MeshFilter filter) && Readable(filter))
                {
                    return filter;
                }

                if (node == material.transform)
                {
                    break;
                }
            }
            MeshFilter nearest = null;
            float closest = float.PositiveInfinity;
            foreach (MeshFilter filter in material.GetComponentsInChildren<MeshFilter>())
            {
                if (!Readable(filter) || !filter.TryGetComponent(out MeshRenderer renderer))
                {
                    continue;
                }

                float distance = renderer.bounds.SqrDistance(hit.point);
                if (distance >= closest)
                {
                    continue;
                }

                closest = distance;
                nearest = filter;
            }
            return nearest;
        }

        // check the filter has mesh data the solver can read
        static bool Readable(MeshFilter filter) => filter.sharedMesh != null && filter.sharedMesh.isReadable;

        // sample rebound pts with the exit vel and Unity gravity
        static Vector3[] BuildReboundPath(Vector3 origin, Vector3 velocity)
        {
            const int segments = 20;
            const float flightTime = 0.4f; // how far into the flight the line samples, in secs
            Vector3[] points = new Vector3[segments + 1];
            Vector3 gravity = Physics.gravity;
            for (int i = 0; i <= segments; i++)
            {
                float time = flightTime * i / segments;
                points[i] = origin + velocity * time + gravity * (0.5f * time * time);
            }

            return points;
        }

        // project the world pts onto the Game view so walls cant hide the line
        void OnGUI()
        {
            if (!m_DrawReboundPath || Event.current.type != EventType.Repaint || m_ShotPaths.Count == 0 || m_Player == null)
            {
                return;
            }

            Camera cam = m_Player.ViewCamera;
            if (cam == null)
            {
                return;
            }

            Color oldColor = GUI.color;
            foreach (ShotPath path in m_ShotPaths)
            {
                DrawPath(cam, path.Trail, Color.cyan);
                if (path.Rebound != null)
                {
                    DrawPath(cam, path.Rebound, Color.yellow);
                }
            }
            GUI.color = oldColor;
        }

        static void DrawPath(Camera cam, IReadOnlyList<Vector3> path, Color color)
        {
            const float width = 4f;
            float near = cam.nearClipPlane + 0.001f;
            for (int i = 1; i < path.Count; i++)
            {
                Vector3 a = cam.WorldToScreenPoint(path[i - 1]);
                Vector3 b = cam.WorldToScreenPoint(path[i]);
                if (a.z < near && b.z < near)
                {
                    continue;
                }

                // clip at the near plane before drawing a seg through the cam
                if (a.z < near)
                {
                    a = cam.WorldToScreenPoint(Vector3.Lerp(path[i - 1], path[i], (near - a.z) / (b.z - a.z)));
                }

                if (b.z < near)
                {
                    b = cam.WorldToScreenPoint(Vector3.Lerp(path[i], path[i - 1], (near - b.z) / (a.z - b.z)));
                }

                Vector2 start = new Vector2(a.x, Screen.height - a.y);
                Vector2 delta = new Vector2(b.x - a.x, a.y - b.y);
                float len = delta.magnitude;
                if (len < 0.5f)
                {
                    continue;
                }

                Matrix4x4 oldMatrix = GUI.matrix;
                GUIUtility.RotateAroundPivot(Mathf.Atan2(delta.y, delta.x) * Mathf.Rad2Deg, start);
                GUI.color = Color.black;
                GUI.DrawTexture(new Rect(start.x, start.y - 3f, len, 6f), Texture2D.whiteTexture);
                GUI.color = color;
                GUI.DrawTexture(new Rect(start.x, start.y - width * 0.5f, len, width), Texture2D.whiteTexture);
                GUI.matrix = oldMatrix;
            }

            // keep an end marker visible when the trail is straight down the cam dir
            if (path.Count == 0)
            {
                return;
            }

            Vector3 end = cam.WorldToScreenPoint(path[path.Count - 1]);
            if (end.z < near)
            {
                return;
            }

            GUI.color = Color.black;
            GUI.DrawTexture(new Rect(end.x - 4f, Screen.height - end.y - 4f, 8f, 8f), Texture2D.whiteTexture);
            GUI.color = color;
            GUI.DrawTexture(new Rect(end.x - 3f, Screen.height - end.y - 3f, 6f, 6f), Texture2D.whiteTexture);
        }
    }
}
