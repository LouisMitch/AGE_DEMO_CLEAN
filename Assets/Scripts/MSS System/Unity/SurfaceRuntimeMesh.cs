using UnityEngine;

namespace Ballistic.MSS
{
    public class SurfaceRuntimeMesh : MonoBehaviour
    {
        // track the runtime mesh so it can be freed
        Mesh m_OwnedMesh;

        // assign a new render mesh and take ownership
        internal void Apply(MeshFilter filter, Mesh mesh)
        {
            filter.sharedMesh = mesh;
            TakeOwner(mesh);
        }

        // free the previous generated mesh before tracking the new one
        internal void TakeOwner(Mesh mesh)
        {
            if (m_OwnedMesh == mesh)
            {
                return;
            }

            if (m_OwnedMesh != null)
            {
                Destroy(m_OwnedMesh);
            }

            m_OwnedMesh = mesh;
        }

        // free the last owned mesh with the obj
        void OnDestroy()
        {
            if (m_OwnedMesh != null)
            {
                Destroy(m_OwnedMesh);
            }
        }
    }
}
