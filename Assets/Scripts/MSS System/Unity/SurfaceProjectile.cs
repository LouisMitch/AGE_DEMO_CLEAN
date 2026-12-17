using UnityEngine;
using UnityEngine.Serialization;

namespace Ballistic.MSS
{
    public class SurfaceProjectile : MonoBehaviour
    {
        // target edge spacing is 1 sim unit
        const float LatticeSpacing = 1f;

        [Header("Projectile")]
        [FormerlySerializedAs("sourceMesh")]
        [SerializeField] MeshFilter m_SourceMesh;
        [FormerlySerializedAs("material")]
        [SerializeField] SurfaceMaterial m_Material = SurfaceMaterial.Default;

        [Header("Impact")]
        [FormerlySerializedAs("simulation")]
        [SerializeField] SurfaceInstantImpact.Settings m_Simulation = SurfaceInstantImpact.Settings.Default;
        [FormerlySerializedAs("unityEntrySpeed")]
        [Tooltip("Scales the rebound velocity only. Use Simulation Entry Speed to change the impact.")]
        [SerializeField, Min(0f)] float m_UnityEntrySpeed = 100f;

        // keep one proj build to reuse between shots
        SurfaceInstantImpact.PreparedProjectile m_Prepared;

        public float UnityEntrySpeed => m_UnityEntrySpeed;
        public SurfaceInstantImpact.Settings Simulation
        {
            get
            {
                SurfaceInstantImpact.Settings settings = m_Simulation;
                settings.Spacing = LatticeSpacing;
                return settings;
            }
        }
        internal Material PreviewMaterial
        {
            get
            {
                MeshFilter filter = FindSourceMesh();
                return filter != null && filter.TryGetComponent(out MeshRenderer renderer)
                    ? renderer.sharedMaterial : null;
            }
        }

        // build the cache on first use and reuse it after
        public SurfaceInstantImpact.PreparedProjectile Prepare()
        {
            if (m_Prepared != null)
            {
                return m_Prepared;
            }

            MeshFilter filter = FindSourceMesh();
            m_Prepared = SurfaceInstantImpact.PrepareProjectile(filter, m_Material, LatticeSpacing,
                m_Simulation.UnityUnitsPerSimUnit, m_Simulation.MaximumFaces);
            return m_Prepared;
        }

        // use assigned filter or find one on the obj
        MeshFilter FindSourceMesh() => m_SourceMesh != null ? m_SourceMesh : GetComponentInChildren<MeshFilter>(true);

        // discard cache after inspector changes
        void OnValidate()
        {
            m_Prepared = null;
        }
    }
}
