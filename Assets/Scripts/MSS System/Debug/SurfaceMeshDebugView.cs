using Ballistics.Core;
using UnityEngine;
using UnityEngine.Serialization;

namespace Ballistic.MSS
{
    // preview the generated mesh and sim nodes

    public class SurfaceMeshDebugView : MonoBehaviour
    {
        public enum InputKind
        {
            Projectile, TargetPatch
        }

        // mesh and transform used for gen
        [Header("Input")]
        [FormerlySerializedAs("sourceMesh")]
        [SerializeField] MeshFilter m_SourceMesh;

        // full proj or local tgt patch
        [FormerlySerializedAs("kind")]
        [SerializeField] InputKind m_Kind = InputKind.Projectile;

        [Header("Target Patch")]
        [FormerlySerializedAs("targetImpactPointLocal")]
        [Tooltip("Impact point in local mesh coordinates.")]
        [SerializeField] Vector3 m_TargetImpactPointLocal;

        // movable patch radius in sim units
        [FormerlySerializedAs("targetRadius")]
        [SerializeField, Min(0.0001f)] float m_TargetRadius = 0.2f;
        [FormerlySerializedAs("guardBandWidth")]
        [SerializeField, Min(0f)] float m_GuardBandWidth = 0.1f;

        // target edge len in sim units
        [Header("Mesh Generation")]
        [FormerlySerializedAs("spacing")]
        [SerializeField, Min(0.0001f)] float m_Spacing = 0.05f;

        // scale from sim to Unity units
        [FormerlySerializedAs("unityUnitsPerSimUnit")]
        [SerializeField, Min(0.0001f)] float m_UnityUnitsPerSimUnit = 1f;

        // cap on gen faces
        [FormerlySerializedAs("maximumFaces")]
        [SerializeField, Min(1)] int m_MaximumFaces = 250000;

        // mat used for the generated body
        [FormerlySerializedAs("material")]
        [SerializeField] SurfaceMaterial m_Material = default(SurfaceMaterial);

        [Header("Debug")]
        [FormerlySerializedAs("drawEdges")]
        [SerializeField] bool m_DrawEdges = true;
        [FormerlySerializedAs("drawNodes")]
        [SerializeField] bool m_DrawNodes = true;
        [FormerlySerializedAs("drawFaces")]
        [SerializeField] bool m_DrawFaces = true;
        [FormerlySerializedAs("drawImpactPoint")]
        [SerializeField] bool m_DrawImpactPoint = true;

        // draw the extra tris used to close the vol
        [FormerlySerializedAs("drawVirtualBoundary")]
        [SerializeField] bool m_DrawVirtualBoundary = true;

        // draw links between opposite verts
        [FormerlySerializedAs("drawBendingConstraints")]
        [SerializeField] bool m_DrawBendingConstraints;

        // gizmo size in Unity units
        [Header("Gizmos")]
        [FormerlySerializedAs("nodeRadius")]
        [SerializeField, Min(0.001f)] float m_NodeRadius = 0.008f;
        [FormerlySerializedAs("edgeColor")]
        [SerializeField] Color m_EdgeColor = Color.cyan;
        [FormerlySerializedAs("faceColor")]
        [SerializeField] Color m_FaceColor = new Color(0.1f, 0.7f, 0.9f, 0.18f);
        [FormerlySerializedAs("anchorColor")]
        [SerializeField] Color m_AnchorColor = Color.yellow;
        [FormerlySerializedAs("nodeColor")]
        [SerializeField] Color m_NodeColor = Color.white;
        [FormerlySerializedAs("impactPointColor")]
        [SerializeField] Color m_ImpactPointColor = Color.red;

        // last mesh gen result
        private SurfaceMeshBuild m_Build;

        // last gen error or top rep
        private string m_LastReport = "no build yet, run Regenerate MSS Surface";
        public SurfaceMeshBuild Build
        {
            get
            {
                return m_Build;
            }
        }

        public string LastReport
        {
            get
            {
                return m_LastReport;
            }
        }


        private void Start()
        {
            if (m_Build == null)
            {
                Regenerate();
            }
        }

        // read the source mesh and rebuild its sim body
        [ContextMenu("Regenerate MSS Surface")]
        public void Regenerate()
        {
            if (m_SourceMesh == null)
            {
                m_SourceMesh = GetComponent<MeshFilter>();
            }

            if (m_SourceMesh == null)
            {
                m_LastReport = "missing MeshFilter Bruh";
                Debug.LogError("MSS meshView: " + m_LastReport, this);
                m_Build = null;
                return;
            }

            // use the default mat if the field is unset tbh works well enough on defualt
            SurfaceMaterial actualMaterial = m_Material.Equals(default(SurfaceMaterial)) ? SurfaceMaterial.Default : m_Material.Valid();
            Vector3 impactPointWorld = m_SourceMesh.transform.TransformPoint(m_TargetImpactPointLocal);
            m_Build = m_Kind == InputKind.Projectile
                ? SurfaceMeshAdapter.GenerateProjectile(m_SourceMesh, m_Spacing, m_UnityUnitsPerSimUnit, actualMaterial, m_MaximumFaces)
                : SurfaceMeshAdapter.GenerateTargetPatch(m_SourceMesh, impactPointWorld, m_TargetRadius, m_Spacing, m_UnityUnitsPerSimUnit, actualMaterial, m_GuardBandWidth, m_MaximumFaces);


            if (m_Build.Generation == null)
            {
                m_LastReport = "mesh gen came back empty";
                Debug.LogError("MSS meshView: " + m_LastReport, this);
                return;
            }

            // log gen counts and topology checks
            SurfaceGenerationResult result = m_Build.Generation;
            m_LastReport = result.Error ?? result.TopRep.ToString();
            Debug.Log("MSS meshGen: kind=" + m_Kind + ", valid=" + result.IsValid + ", nodes=" + (result.Body == null ? 0 : result.Body.Nodes.Length) +
                ", edges=" + (result.Body == null ? 0 : result.Body.Edges.Length) + ", faces=" + (result.Body == null ? 0 : result.Body.Faces.Length) +
                ", weldedVerts=" + result.WeldedInputVertCount + ", subRounds=" + result.SubRounds +
                (m_Kind == InputKind.TargetPatch ? ", hitOffset=" + m_Build.ImpactPointProjectionDistance + " unity, patchRadius=" + m_TargetRadius +
                    " sim, guardBand=" + m_GuardBandWidth + " sim" : "") +
                (result.Body != null ? ", plasticYield=" + result.Body.Material.YieldStrain + ", plasticRate=" + result.Body.Material.RestLenChangeRate + " /simSec" : "") +
                (result.Body != null && result.Body.HasRestVolume ? ", vol=" + result.Body.RestVolume + " sim^3, totalMass=" + result.Body.TotalMass : "") + ", " + result.TopRep, this);
            for (int i = 0; i < result.TopRep.Errors.Count; i++)
            {
                Debug.LogError("MSS meshCheck: " + result.TopRep.Errors[i], this);
            }

            for (int i = 0; i < result.TopRep.Warnings.Count; i++)
            {
                Debug.LogWarning("MSS meshCheck: " + result.TopRep.Warnings[i], this);
            }
        }

        // show the selected mesh and constraint layers
        private void OnDrawGizmos()
        {
            if (m_SourceMesh == null)
            {
                m_SourceMesh = GetComponent<MeshFilter>();
            }

            if (m_Kind == InputKind.TargetPatch && m_DrawImpactPoint)
            {
                // draw the projected impact
                Vector3 impactPointWorld = m_Build != null && m_Kind == InputKind.TargetPatch
                    ? m_Build.OriginWorld
                    : (m_SourceMesh != null ? m_SourceMesh.transform.TransformPoint(m_TargetImpactPointLocal) : transform.TransformPoint(m_TargetImpactPointLocal));

                float markerSize = Mathf.Max(m_NodeRadius * 2.5f, 0.02f * m_UnityUnitsPerSimUnit);
                float crossSize = Mathf.Max(m_Spacing * 0.18f * m_UnityUnitsPerSimUnit, markerSize * 1.5f);

                Gizmos.color = m_ImpactPointColor;
                Gizmos.DrawSphere(impactPointWorld, markerSize);
                Gizmos.DrawLine(impactPointWorld - Vector3.right * crossSize, impactPointWorld + Vector3.right * crossSize);
                Gizmos.DrawLine(impactPointWorld - Vector3.up * crossSize, impactPointWorld + Vector3.up * crossSize);
                Gizmos.DrawLine(impactPointWorld - Vector3.forward * crossSize, impactPointWorld + Vector3.forward * crossSize);
                Gizmos.DrawWireSphere(impactPointWorld, m_TargetRadius * m_UnityUnitsPerSimUnit);
            }
            if (m_Build == null || m_Build.Generation == null || m_Build.Generation.Body == null)
            {
                return;
            }

            // use the build scale and origin for gizmos
            SurfaceBody body = m_Build.Generation.Body;
            float scale = m_Build.UnityUnitsPerSimUnit;
            Vector3 origin = m_Build.OriginWorld;
            if (m_DrawFaces)
            {
                Gizmos.color = m_FaceColor;
                for (int i = 0; i < body.Faces.Length; i++)
                {
                    SurfaceFace face = body.Faces[i];
                    Gizmos.DrawLine(World(origin, scale, body.Nodes[face.A].Pos), World(origin, scale, body.Nodes[face.B].Pos));
                    Gizmos.DrawLine(World(origin, scale, body.Nodes[face.B].Pos), World(origin, scale, body.Nodes[face.C].Pos));
                    Gizmos.DrawLine(World(origin, scale, body.Nodes[face.C].Pos), World(origin, scale, body.Nodes[face.A].Pos));
                }
            }
            else if (m_DrawEdges)
            {
                Gizmos.color = m_EdgeColor;
                for (int i = 0; i < body.Edges.Length; i++)
                {
                    Gizmos.DrawLine(World(origin, scale, body.Nodes[body.Edges[i].A].Pos), World(origin, scale, body.Nodes[body.Edges[i].B].Pos));
                }
            }
            if (m_DrawNodes)
            {
                for (int i = 0; i < body.Nodes.Length; i++)
                {
                    SurfaceNode node = body.Nodes[i];
                    Gizmos.color = node.Anchored ? m_AnchorColor : m_NodeColor;
                    Gizmos.DrawSphere(World(origin, scale, node.Pos), m_NodeRadius);
                }
            }
            if (m_DrawVirtualBoundary && body.VirtualBoundaryTriangles.Length >= 3)
            {
                Gizmos.color = Color.magenta;
                for (int i = 0; i + 2 < body.VirtualBoundaryTriangles.Length; i += 3)
                {
                    Vector3 a = BoundaryWorld(body, body.VirtualBoundaryTriangles[i], origin, scale);
                    Vector3 b = BoundaryWorld(body, body.VirtualBoundaryTriangles[i + 1], origin, scale);
                    Vector3 c = BoundaryWorld(body, body.VirtualBoundaryTriangles[i + 2], origin, scale);
                    Gizmos.DrawLine(a, b);
                    Gizmos.DrawLine(b, c);
                    Gizmos.DrawLine(c, a);
                }
            }
            if (m_DrawBendingConstraints)
            {
                Gizmos.color = Color.green;
                for (int i = 0; i < body.BendingConstraints.Length; i++)
                {
                    SurfaceBendingConstraint bend = body.BendingConstraints[i];
                    Gizmos.DrawLine(World(origin, scale, body.Nodes[bend.OppositeA].Pos), World(origin, scale, body.Nodes[bend.OppositeB].Pos));
                }
            }
        }

        // sim pos to world pos for gizmos
        private static Vector3 World(Vector3 origin, float scale, Vec3d p)
        {
            return origin + new Vector3((float)p.X, (float)p.Y, (float)p.Z) * scale;
        }

        // read real or virtual pt and convert to world pos
        private static Vector3 BoundaryWorld(SurfaceBody body, int index, Vector3 origin, float scale)
        {
            return index < body.Nodes.Length ? World(origin, scale, body.Nodes[index].Pos) : World(origin, scale, body.VirtualBoundaryPos[index - body.Nodes.Length]);
        }

        // keep inspector vals in range before gen
        private void OnValidate()
        {
            m_Spacing = Mathf.Max(0.0001f, m_Spacing);
            m_TargetRadius = Mathf.Max(0.0001f, m_TargetRadius);
            m_GuardBandWidth = Mathf.Max(0, m_GuardBandWidth);
            m_UnityUnitsPerSimUnit = Mathf.Max(0.0001f, m_UnityUnitsPerSimUnit);
            m_MaximumFaces = Mathf.Max(1, m_MaximumFaces);
            m_NodeRadius = Mathf.Max(0.001f, m_NodeRadius);
        }
    }
}
