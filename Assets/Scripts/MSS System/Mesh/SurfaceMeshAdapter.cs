using Ballistics.Core;
using UnityEngine;

namespace Ballistic.MSS
{
    /// <summary>mesh/transform bridge.</summary>
    public class SurfaceMeshBuild
    {
        public SurfaceGenerationResult Generation;
        public Vector3 OriginWorld;
        public float UnityUnitsPerSimUnit;
        public float ImpactPointProjectionDistance;
        internal SurfaceMeshData TargetSourceMesh;
        internal bool TargetCapFailed;
        internal bool CanRetryTargetPatch => !IsValid && (TargetCapFailed || Generation?.TopRep.TargetRimFailed == true);
        public bool IsValid
        {
            get
            {
                return Generation != null && Generation.IsValid;
            }
        }
    }

    public static class SurfaceMeshAdapter
    {
        // trace the rendered tris for a more accurate hit pt
        internal static Vector3 FindSurfaceHit(Mesh mesh, Transform meshTransform, Ray ray, float maxDistance, Vector3 colliderHit)
        {
            Matrix4x4 worldToLocal = meshTransform.worldToLocalMatrix;
            Vec3d origin = ToVec(worldToLocal.MultiplyPoint3x4(ray.origin));

            // keep the dir length so ray dist stays in Unity units
            Vec3d direction = ToVec(worldToLocal.MultiplyVector(ray.direction));
            Vector3[] vertices = mesh.vertices;

            // closest tri distance along the ray
            double nearest = double.PositiveInfinity;
            float bestFacing = float.NegativeInfinity;
            float windingSign = meshTransform.localToWorldMatrix.determinant < 0f ? -1f : 1f;
            Vector3 surfaceHit = colliderHit;
            const double edgeHitTolerance = 1e-5;
            const double distanceTieTolerance = 1e-5;
            for (int submesh = 0; submesh < mesh.subMeshCount; submesh++)
            {
                if (mesh.GetTopology(submesh) != MeshTopology.Triangles)
                {
                    continue;
                }

                int[] triangles = mesh.GetTriangles(submesh);
                for (int i = 0; i < triangles.Length; i += 3)
                {
                    Vector3 a = vertices[triangles[i]], b = vertices[triangles[i + 1]], c = vertices[triangles[i + 2]];
                    if (!SurfaceVolumeInitializer.RayTriangle(origin, direction, ToVec(a), ToVec(b), ToVec(c),
                        out double distance, out double u, out double v, edgeHitTolerance) ||
                        distance > maxDistance || distance > nearest + distanceTieTolerance)
                    {
                        continue;
                    }

                    Vector3 normal = Vector3.Cross(meshTransform.TransformVector(b - a), meshTransform.TransformVector(c - a));

                    // at an edge prefer the front face the ray enters over an exit face
                    float facing = -Vector3.Dot(ray.direction, normal.normalized) * windingSign;
                    if (distance >= nearest - distanceTieTolerance && facing <= bestFacing)
                    {
                        continue;
                    }

                    nearest = distance;
                    bestFacing = facing;
                    double w = 1.0 - u - v;
                    surfaceHit = System.Math.Min(w, System.Math.Min(u, v)) <= edgeHitTolerance
                        ? meshTransform.TransformPoint(InsetEdgeHit(a, b, c, w, u, v))
                        : ray.GetPoint((float)distance);
                }
            }

            return surfaceHit;
        }

        // move an exact edge hit slightly inside its tri
        internal static Vector3 InsetEdgeHit(Vector3 a, Vector3 b, Vector3 c, double w, double u, double v)
        {
            // nudge the hit off the edge so cap rays start on one face
            const double minimumWeight = 0.005;
            w = System.Math.Max(w, minimumWeight);
            u = System.Math.Max(u, minimumWeight);
            v = System.Math.Max(v, minimumWeight);
            double sum = w + u + v;
            return a + (b - a) * (float)(u / sum) + (c - a) * (float)(v / sum);
        }

        // convert vec type only
        static Vec3d ToVec(Vector3 v)
        {
            return new Vec3d(v.x, v.y, v.z);
        }

        // read the full proj mesh into the sim
        public static SurfaceMeshBuild GenerateProjectile(MeshFilter meshFilter, float spacingSim, float unityUnitsPerSimUnit, SurfaceMaterial material, int maximumFaces = 250000)
        {
            Vector3 origin = meshFilter != null ? meshFilter.transform.position : Vector3.zero;

            return Generate(meshFilter != null ? meshFilter.sharedMesh : null, meshFilter != null ? meshFilter.transform : null,
                origin, SurfaceBodyKind.Projectile, spacingSim, 0, 0, unityUnitsPerSimUnit, material, maximumFaces);
        }

        // mesh filter wrapper for a local patch
        public static SurfaceMeshBuild GenerateTargetPatch(MeshFilter meshFilter, Vector3 impactPointWorld, float radiusSim, float spacingSim,
            float unityUnitsPerSimUnit, SurfaceMaterial material, float guardBandWidthSim, int maximumFaces = 250000)
        {
            return GenerateTargetPatch(meshFilter != null ? meshFilter.sharedMesh : null, meshFilter != null ? meshFilter.transform : null,
                impactPointWorld, radiusSim, spacingSim, unityUnitsPerSimUnit, material, guardBandWidthSim, maximumFaces);
        }

        // build a local patch from a mesh and its transform
        internal static SurfaceMeshBuild GenerateTargetPatch(Mesh mesh, Transform meshTransform, Vector3 impactPointWorld, float radiusSim,
            float spacingSim, float unityUnitsPerSimUnit, SurfaceMaterial material, float guardBandWidthSim, int maximumFaces,
            bool preserveTargetTopology = false, Vec3d? volumeDirection = null)
        {
            return Generate(mesh, meshTransform, impactPointWorld, SurfaceBodyKind.Target, spacingSim, radiusSim,
                guardBandWidthSim, unityUnitsPerSimUnit, material, maximumFaces, preserveTargetTopology, volumeDirection);
        }

        // project the hit, set sim coords, then init mesh and vol
        static SurfaceMeshBuild Generate(Mesh mesh, Transform meshTransform, Vector3 originWorld, SurfaceBodyKind kind, float spacingSim,
            float radiusSim, float guardBandWidthSim, float scale, SurfaceMaterial material, int maximumFaces,
            bool preserveTargetTopology = false, Vec3d? volumeDirection = null)
        {
            SurfaceMeshBuild output = new SurfaceMeshBuild { OriginWorld = originWorld, UnityUnitsPerSimUnit = Mathf.Max(0.000001f, scale) };
            if (mesh == null || meshTransform == null || !mesh.isReadable)
            {
                output.Generation = new SurfaceGenerationResult { Error = "need a mesh and its transform" };
                output.Generation.TopRep.Errors.Add(output.Generation.Error);
                return output;
            }

            // read mesh verts and tris
            Vector3[] sourceVertices = mesh.vertices;
            int[] triangles = mesh.triangles;

            if (kind == SurfaceBodyKind.Target)
            {
                Vector3 closest = originWorld;
                float closestDistanceSq = float.PositiveInfinity;
                for (int t = 0; t + 2 < triangles.Length; t += 3)
                {
                    int ia = triangles[t], ib = triangles[t + 1], ic = triangles[t + 2];
                    if (ia < 0 || ib < 0 || ic < 0 || ia >= sourceVertices.Length || ib >= sourceVertices.Length || ic >= sourceVertices.Length)
                    {
                        continue;
                    }

                    Vector3 a = meshTransform.TransformPoint(sourceVertices[ia]);
                    Vector3 b = meshTransform.TransformPoint(sourceVertices[ib]);
                    Vector3 c = meshTransform.TransformPoint(sourceVertices[ic]);
                    Vector3 candidate = ClosestPointOnTriangle(originWorld, a, b, c);
                    float distanceSq = (candidate - originWorld).sqrMagnitude;
                    if (distanceSq < closestDistanceSq)
                    {
                        closestDistanceSq = distanceSq;
                        closest = candidate;
                    }
                }
                if (float.IsInfinity(closestDistanceSq))
                {
                    output.Generation = new SurfaceGenerationResult { Error = "no valid tgt tris to snap the hit to" };
                    output.Generation.TopRep.Errors.Add(output.Generation.Error);
                    return output;
                }
                output.ImpactPointProjectionDistance = Mathf.Sqrt(closestDistanceSq);
                originWorld = closest;
                output.OriginWorld = originWorld;
            }

            // sim pos relative to the hit or proj origin
            Vec3d[] vertices = new Vec3d[sourceVertices.Length];
            float inverseScale = 1f / output.UnityUnitsPerSimUnit;
            for (int i = 0; i < sourceVertices.Length; i++)
            {
                Vector3 relativeSim = (meshTransform.TransformPoint(sourceVertices[i]) - originWorld) * inverseScale;
                vertices[i] = new Vec3d(relativeSim.x, relativeSim.y, relativeSim.z);
            }

            SurfaceGenerationSettings settings = SurfaceGenerationSettings.Default;
            settings.Kind = kind;
            settings.Spacing = spacingSim;
            settings.RegionCentre = new Vec3d(0, 0, 0);
            settings.RegionRadius = radiusSim;
            settings.GuardBandWidth = guardBandWidthSim;
            settings.MaximumFaceCount = maximumFaces;
            settings.PreserveTargetTopology = preserveTargetTopology;
            settings.Material = material;
            SurfaceMeshData meshData = new SurfaceMeshData(vertices, triangles);
            if (kind == SurfaceBodyKind.Target)
            {
                output.TargetSourceMesh = meshData;
            }

            output.Generation = SurfaceMeshGenerator.Generate(meshData, settings);
            if (!output.Generation.IsValid)
            {
                return output;
            }

            string volumeError;
            bool volumeReady = kind == SurfaceBodyKind.Projectile
                ? SurfaceVolumeInitializer.InitializeProjectile(output.Generation.Body, out volumeError)
                : SurfaceVolumeInitializer.InitializeTarget(output.Generation.Body, meshData, volumeDirection,
                    out volumeError, out output.TargetCapFailed);
            if (!volumeReady)
            {
                output.Generation.Error = volumeError;
                output.Generation.TopRep.Errors.Add("vol setup failed: " + volumeError);
                output.Generation.TopRep.IsValid = false;
            }

            return output;
        }

        // nearest pt on the tri, including edges and corners
        internal static Vector3 ClosestPointOnTriangle(Vector3 p, Vector3 a, Vector3 b, Vector3 c)
        {
            Vector3 ab = b - a, ac = c - a, ap = p - a;
            float d1 = Vector3.Dot(ab, ap), d2 = Vector3.Dot(ac, ap);
            if (d1 <= 0 && d2 <= 0)
            {
                return a;
            }

            Vector3 bp = p - b;
            float d3 = Vector3.Dot(ab, bp), d4 = Vector3.Dot(ac, bp);
            if (d3 >= 0 && d4 <= d3)
            {
                return b;
            }

            float vc = d1 * d4 - d3 * d2;
            if (vc <= 0 && d1 >= 0 && d3 <= 0)
            {
                return a + ab * (d1 / (d1 - d3));
            }

            Vector3 cp = p - c;
            float d5 = Vector3.Dot(ab, cp), d6 = Vector3.Dot(ac, cp);
            if (d6 >= 0 && d5 <= d6)
            {
                return c;
            }

            float vb = d5 * d2 - d1 * d6;
            if (vb <= 0 && d2 >= 0 && d6 <= 0)
            {
                return a + ac * (d2 / (d2 - d6));
            }

            float va = d3 * d6 - d5 * d4;
            if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0)
            {
                return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
            }

            float inverse = 1f / (va + vb + vc);
            return a + ab * (vb * inverse) + ac * (vc * inverse);
        }
    }
}
