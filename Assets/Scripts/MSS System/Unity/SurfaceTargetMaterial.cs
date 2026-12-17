using UnityEngine;
using UnityEngine.Serialization;

namespace Ballistic.MSS
{
    public class SurfaceTargetMaterial : MonoBehaviour
    {
        // lets shots use this obj as a tgt and sets its mat
        [Header("Target")]
        [FormerlySerializedAs("material")]
        [SerializeField] SurfaceMaterial m_Material = SurfaceMaterial.Default;

        public SurfaceMaterial Material => m_Material;
    }
}
