using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;
using EdgeKey = Ballistic.MSS.SurfaceMeshGenerator.EdgeKey;
using WorkFace = Ballistic.MSS.SurfaceMeshGenerator.WorkFace;

namespace Ballistic.MSS
{
    internal static class SurfaceTargetRefinement
    {
        // sub both sides of shared edges, keep UV copies separate
        internal static bool TryRefine(Mesh source, Transform transform, Vector3 hit, float radius,
            float spacing, int faceBudget, out Mesh refined, out string error)
        {
            refined = source;
            error = null;

            // local verts for writeback and world verts for hit dist checks
            List<Vector3> positions = new List<Vector3>(source.vertices);
            List<Vector3> world = new List<Vector3>(positions.Count);
            foreach (Vector3 position in positions)
            {
                world.Add(transform.TransformPoint(position));
            }

            // tris kept per submesh so mat slots survive splits
            List<WorkFace>[] faces = new List<WorkFace>[source.subMeshCount];
            int initialFaceCount = 0;
            for (int submesh = 0; submesh < faces.Length; submesh++)
            {
                if (source.GetTopology(submesh) != MeshTopology.Triangles)
                {
                    error = "tgt sub needs tri submeshes";
                    return false;
                }
                int[] indices = source.GetTriangles(submesh);
                List<WorkFace> list = faces[submesh] = new List<WorkFace>(indices.Length / 3);
                for (int i = 0; i < indices.Length; i += 3)
                {
                    list.Add(new WorkFace(indices[i], indices[i + 1], indices[i + 2]));
                }

                initialFaceCount += list.Count;
            }

            // shared pos ids carry edge splits across UV seams
            Dictionary<Vector3, int> geometricIndices = new Dictionary<Vector3, int>();
            List<int> geometry = new List<int>(positions.Count);
            foreach (Vector3 position in positions)
            {
                geometry.Add(GeometricIndex(geometricIndices, position));
            }

            // marked edges, midpoint idx map and new vert sources
            HashSet<EdgeKey> splitEdges = new HashSet<EdgeKey>();
            Dictionary<EdgeKey, int> midpoints = new Dictionary<EdgeKey, int>();
            List<EdgeKey> newVertices = new List<EdgeKey>();

            // compare squared distances to skip square roots
            float radiusSquared = radius * radius;
            float spacingSquared = spacing * spacing;
            for (int round = 0; ; round++)
            {
                splitEdges.Clear();
                midpoints.Clear();
                foreach (List<WorkFace> submesh in faces)
                {
                    foreach (WorkFace face in submesh)
                    {
                        Vector3 nearest = SurfaceMeshAdapter.ClosestPointOnTriangle(hit, world[face.A], world[face.B], world[face.C]);
                        if ((nearest - hit).sqrMagnitude > radiusSquared)
                        {
                            continue;
                        }

                        Mark(face.A, face.B);
                        Mark(face.B, face.C);
                        Mark(face.C, face.A);
                    }
                }

                if (splitEdges.Count == 0)
                {
                    break;
                }

                if (round >= 24)
                {
                    error = "tgt sub couldn't reach spacing";
                    return false;
                }

                // count refined tris against the allocation budget
                int faceCount = 0;
                for (int submesh = 0; submesh < faces.Length; submesh++)
                {
                    List<WorkFace> next = new List<WorkFace>(faces[submesh].Count);
                    foreach (WorkFace face in faces[submesh])
                    {
                        AddMidpoint(face.A, face.B);
                        AddMidpoint(face.B, face.C);
                        AddMidpoint(face.C, face.A);
                        int before = next.Count;
                        SurfaceMeshGenerator.SplitFace(face, midpoints, next);
                        faceCount += next.Count - before;
                        if (faceCount - initialFaceCount > faceBudget)
                        {
                            error = "tgt sub hit tri cap, try higher spacing or smaller patchRadius";
                            return false;
                        }
                    }
                    faces[submesh] = next;
                }
            }

            if (newVertices.Count == 0)
            {
                return true;
            }

            refined = new Mesh { name = source.name, indexFormat = positions.Count > 65535 ? IndexFormat.UInt32 : source.indexFormat };
            refined.SetVertices(positions);
            List<Vector3> normals = new List<Vector3>();
            source.GetNormals(normals);
            if (normals.Count != 0)
            {
                foreach (EdgeKey edge in newVertices)
                {
                    normals.Add((normals[edge.A] + normals[edge.B]).normalized);
                }

                refined.SetNormals(normals);
            }
            List<Vector4> tangents = new List<Vector4>();
            source.GetTangents(tangents);
            if (tangents.Count != 0)
            {
                foreach (EdgeKey edge in newVertices)
                {
                    Vector4 a = tangents[edge.A], b = tangents[edge.B];
                    Vector3 tangent = ((Vector3)a + (Vector3)b).normalized;
                    tangents.Add(new Vector4(tangent.x, tangent.y, tangent.z, a.w));
                }
                refined.SetTangents(tangents);
            }
            List<Color> colors = new List<Color>();
            source.GetColors(colors);
            if (colors.Count != 0)
            {
                foreach (EdgeKey edge in newVertices)
                {
                    colors.Add((colors[edge.A] + colors[edge.B]) * 0.5f);
                }

                refined.SetColors(colors);
            }
            for (int channel = 0; channel < 8; channel++)
            {
                List<Vector4> uv = new List<Vector4>();
                source.GetUVs(channel, uv);
                if (uv.Count == 0)
                {
                    continue;
                }

                foreach (EdgeKey edge in newVertices)
                {
                    uv.Add((uv[edge.A] + uv[edge.B]) * 0.5f);
                }

                refined.SetUVs(channel, uv);
            }

            refined.subMeshCount = faces.Length;
            for (int submesh = 0; submesh < faces.Length; submesh++)
            {
                List<int> indices = new List<int>(faces[submesh].Count * 3);
                foreach (WorkFace face in faces[submesh])
                {
                    indices.Add(face.A);
                    indices.Add(face.B);
                    indices.Add(face.C);
                }
                refined.SetTriangles(indices, submesh, false);
            }
            refined.RecalculateBounds();
            return true;

            // flag a long edge for all tris sharing its pos ids
            void Mark(int a, int b)
            {
                if ((world[a] - world[b]).sqrMagnitude > spacingSquared)
                {
                    splitEdges.Add(new EdgeKey(geometry[a], geometry[b]));
                }
            }

            // reuse one midpoint per render edge, keep UV copies separate
            void AddMidpoint(int a, int b)
            {
                if (!splitEdges.Contains(new EdgeKey(geometry[a], geometry[b])))
                {
                    return;
                }

                EdgeKey edge = new EdgeKey(a, b);
                if (midpoints.ContainsKey(edge))
                {
                    return;
                }

                int index = positions.Count;
                Vector3 position = (positions[a] + positions[b]) * 0.5f;
                midpoints.Add(edge, index);
                positions.Add(position);
                world.Add(transform.TransformPoint(position));
                geometry.Add(GeometricIndex(geometricIndices, position));
                newVertices.Add(edge);
            }
        }

        // same pos gets the same geom id
        static int GeometricIndex(Dictionary<Vector3, int> indices, Vector3 position)
        {
            if (indices.TryGetValue(position, out int index))
            {
                return index;
            }

            index = indices.Count;
            indices.Add(position, index);
            return index;
        }
    }
}
