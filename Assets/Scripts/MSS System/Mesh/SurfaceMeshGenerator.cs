using System;
using System.Collections.Generic;
using Ballistics.Core;

namespace Ballistic.MSS
{
    // source verts and tris in sim space
    public class SurfaceMeshData
    {
        public Vec3d[] Vertices;
        public int[] Triangles;
        public SurfaceMeshData(Vec3d[] vertices, int[] triangles)
        {
            Vertices = vertices;
            Triangles = triangles;
        }
    }

    public struct SurfaceGenerationSettings
    {
        public SurfaceBodyKind Kind;
        public double Spacing;
        public double WeldTolerance;
        public Vec3d RegionCentre;
        public double RegionRadius;
        public double GuardBandWidth;
        public int MaximumFaceCount;
        public bool PreserveTargetTopology;
        public SurfaceMaterial Material;

        public static SurfaceGenerationSettings Default
        {
            get
            {
                return new SurfaceGenerationSettings
                {
                    Kind = SurfaceBodyKind.Projectile,
                    Spacing = 0.05,
                    WeldTolerance = 0,
                    RegionCentre = new Vec3d(0, 0, 0),
                    RegionRadius = 0.2,
                    GuardBandWidth = 0.1,
                    MaximumFaceCount = 250000,
                    Material = SurfaceMaterial.Default
                };
            }
        }
    }

    // split shared edges on both sides so sub leaves no gaps
    public static class SurfaceMeshGenerator
    {
        const double AreaEpsilon = 1e-18;

        // make the sim body from source tris and settings
        public static SurfaceGenerationResult Generate(SurfaceMeshData source, SurfaceGenerationSettings rawSettings)
        {
            SurfaceGenerationResult result = new SurfaceGenerationResult();
            if (source == null || source.Vertices == null || source.Triangles == null)
            {
                return Fail(result, "missing mesh buffers");
            }

            if (source.Vertices.Length < 3 || source.Triangles.Length < 3 || source.Triangles.Length % 3 != 0)
            {
                return Fail(result, "need verts and tri indices in groups of 3");
            }

            SurfaceGenerationSettings settings = Sanitize(rawSettings);
            if (!Finite(settings.Spacing) || settings.Spacing <= 0)
            {
                return Fail(result, "bad spacing, needs a finite val above 0");
            }

            if (!Finite(settings.RegionCentre.X) || !Finite(settings.RegionCentre.Y) || !Finite(settings.RegionCentre.Z))
            {
                return Fail(result, "bad patch centre, pos needs to be finite");
            }

            if (settings.Kind == SurfaceBodyKind.Target && (!Finite(settings.RegionRadius) || settings.RegionRadius <= 0))
            {
                return Fail(result, "bad patchRadius, needs a finite val above 0");
            }

            if (settings.Kind == SurfaceBodyKind.Target && (!Finite(settings.GuardBandWidth) || settings.GuardBandWidth < 0))
            {
                return Fail(result, "bad guardBand, needs a finite val of 0 or more");
            }

            // dist allowed when merging verts into one sim node
            double weldTolerance = settings.WeldTolerance > 0 ? settings.WeldTolerance : Math.Max(1e-10, settings.Spacing * 1e-6);
            List<Vec3d> vertices = new List<Vec3d>();
            int[] remap;
            if (!WeldVertices(source.Vertices, weldTolerance, vertices, out remap, result))
            {
                return result;
            }

            result.WeldedInputVertCount = source.Vertices.Length - vertices.Count;

            List<WorkFace> faces = new List<WorkFace>();
            for (int t = 0; t < source.Triangles.Length; t += 3)
            {
                int ia = source.Triangles[t], ib = source.Triangles[t + 1], ic = source.Triangles[t + 2];
                if (ia < 0 || ib < 0 || ic < 0 || ia >= remap.Length || ib >= remap.Length || ic >= remap.Length)
                {
                    return Fail(result, "input tri " + (t / 3) + " has a vert index out of range");
                }

                int a = remap[ia], b = remap[ib], c = remap[ic];
                if (a == b || b == c || c == a || TriangleArea(vertices[a], vertices[b], vertices[c]) <= AreaEpsilon)
                {
                    result.TopRep.DegenerateFaceCount++;
                    continue;
                }
                Vec3d closestInputPoint = ClosestPointOnTriangle(settings.RegionCentre, vertices[a], vertices[b], vertices[c]);
                if (settings.Kind == SurfaceBodyKind.Target &&
                    (closestInputPoint - settings.RegionCentre).SqrLength >
                    (settings.RegionRadius + settings.GuardBandWidth + settings.Spacing) * (settings.RegionRadius + settings.GuardBandWidth + settings.Spacing))
                {
                    continue;
                }

                faces.Add(new WorkFace(a, b, c));
            }
            if (faces.Count == 0)
            {
                return Fail(result, "no usable src tris in the patch");
            }

            if (faces.Count > settings.MaximumFaceCount)
            {
                return Fail(result, "input over maxFaces");
            }

            while (settings.Kind != SurfaceBodyKind.Target || !settings.PreserveTargetTopology)
            {
                List<EdgeKey> longEdges = FindLongEdges(faces, vertices, settings.Spacing);
                if (longEdges.Count == 0)
                {
                    break;
                }

                Dictionary<EdgeKey, int> midpoints = new Dictionary<EdgeKey, int>(longEdges.Count);
                for (int i = 0; i < longEdges.Count; i++)
                {
                    EdgeKey edge = longEdges[i];
                    int mid = vertices.Count;
                    vertices.Add((vertices[edge.A] + vertices[edge.B]) * 0.5);
                    midpoints.Add(edge, mid);
                }
                List<WorkFace> refined = new List<WorkFace>(Math.Min(settings.MaximumFaceCount, faces.Count + longEdges.Count * 2));
                for (int i = 0; i < faces.Count; i++)
                {
                    SplitFace(faces[i], midpoints, refined);
                }

                faces = refined;
                result.SubRounds++;
                if (faces.Count > settings.MaximumFaceCount)
                {
                    return Fail(result, "sub hit maxFaces=" + settings.MaximumFaceCount + ", try higher spacing or maxFaces");
                }

                if (result.SubRounds > 128)
                {
                    return Fail(result, "sub went past 128 rounds, check scale and spacing");
                }
            }

            if (settings.Kind == SurfaceBodyKind.Target)
            {
                double[] surfaceDistances = CalculateSurfaceDistances(vertices, faces, settings.RegionCentre);
                double patchDistance = settings.RegionRadius + settings.GuardBandWidth;
                bool[] selected = new bool[faces.Count];
                for (int i = 0; i < faces.Count; i++)
                {
                    WorkFace f = faces[i];
                    selected[i] = surfaceDistances[f.A] <= patchDistance || surfaceDistances[f.B] <= patchDistance ||
                        surfaceDistances[f.C] <= patchDistance;
                }
                int addedFaces = RepairPatchRim(faces, selected);
                if (addedFaces > 0)
                {
                    result.TopRep.Warnings.Add("patched pinches in tgt rim with " + addedFaces + " nearby src tris");
                }

                List<WorkFace> patchFaces = new List<WorkFace>();
                for (int i = 0; i < faces.Count; i++)
                {
                    if (selected[i])
                    {
                        patchFaces.Add(faces[i]);
                    }
                }

                faces = patchFaces;
                if (faces.Count == 0)
                {
                    return Fail(result, "no tgt faces left in the patch after sub");
                }

                if (!RepairWinding(faces, result.TopRep))
                {
                    return Fail(result, "couldn't line up face winding, check mesh top");
                }

                SurfaceBody targetBody = BuildBody(vertices, faces, settings, result.TopRep, surfaceDistances, out int[] nodeRemap);
                result.SourceVertToNode = new int[remap.Length];
                for (int i = 0; i < remap.Length; i++)
                {
                    result.SourceVertToNode[i] = nodeRemap[remap[i]];
                }

                result.Body = targetBody;
                ValidateTopology(targetBody, result.TopRep, settings.Kind);
                FinalizeValidation(result, settings.Kind);
                return result;
            }

            if (!RepairWinding(faces, result.TopRep))
            {
                return Fail(result, "couldn't line up face winding, check mesh top");
            }

            SurfaceBody body = BuildBody(vertices, faces, settings, result.TopRep, null, out _);
            result.Body = body;
            ValidateTopology(body, result.TopRep, settings.Kind);
            FinalizeValidation(result, settings.Kind);
            return result;
        }

        // groups of tris can touch at one rim vert, fill the gaps with src tris
        internal static int RepairPatchRim(List<WorkFace> faces, bool[] selected)
        {
            Dictionary<EdgeKey, int> edgeCounts = new Dictionary<EdgeKey, int>();
            Dictionary<int, int> rimDegree = new Dictionary<int, int>();
            HashSet<int> badRim = new HashSet<int>();
            bool[] candidate = selected;
            int added = 0;
            const int maxPasses = 3;
            for (int pass = 0; pass <= maxPasses; pass++)
            {
                edgeCounts.Clear();
                rimDegree.Clear();
                badRim.Clear();
                for (int i = 0; i < faces.Count; i++)
                {
                    if (!candidate[i])
                    {
                        continue;
                    }

                    WorkFace f = faces[i];
                    CountEdge(f.A, f.B);
                    CountEdge(f.B, f.C);
                    CountEdge(f.C, f.A);
                }
                foreach (KeyValuePair<EdgeKey, int> edge in edgeCounts)
                {
                    if (edge.Value > 2)
                    {
                        return 0;
                    }

                    if (edge.Value != 1)
                    {
                        continue;
                    }

                    CountRimEdge(edge.Key.A);
                    CountRimEdge(edge.Key.B);
                }
                if (rimDegree.Count == 0)
                {
                    return 0;
                }

                foreach (KeyValuePair<int, int> node in rimDegree)
                {
                    if (node.Value != 2)
                    {
                        badRim.Add(node.Key);
                    }
                }

                if (badRim.Count == 0)
                {
                    if (added > 0)
                    {
                        Array.Copy(candidate, selected, selected.Length);
                    }

                    return added;
                }
                if (pass == maxPasses)
                {
                    return 0;
                }

                if (ReferenceEquals(candidate, selected))
                {
                    candidate = (bool[])selected.Clone();
                }

                int addedThisPass = 0;
                for (int i = 0; i < faces.Count; i++)
                {
                    if (candidate[i])
                    {
                        continue;
                    }

                    WorkFace f = faces[i];
                    if (!badRim.Contains(f.A) && !badRim.Contains(f.B) && !badRim.Contains(f.C))
                    {
                        continue;
                    }

                    candidate[i] = true;
                    addedThisPass++;
                }
                if (addedThisPass == 0)
                {
                    return 0;
                }

                added += addedThisPass;
            }
            return 0;

            void CountEdge(int a, int b)
            {
                EdgeKey key = new EdgeKey(a, b);
                edgeCounts.TryGetValue(key, out int count);
                edgeCounts[key] = count + 1;
            }

            void CountRimEdge(int node)
            {
                rimDegree.TryGetValue(node, out int count);
                rimDegree[node] = count + 1;
            }
        }

        // turn topology counts into warnings and errors
        static void FinalizeValidation(SurfaceGenerationResult result, SurfaceBodyKind kind)
        {
            if (result.TopRep.DegenerateFaceCount > 0)
            {
                result.TopRep.Warnings.Add("skipped " + result.TopRep.DegenerateFaceCount + " degenerate src faces");
            }

            if (result.TopRep.NonManifoldEdgeCount > 0)
            {
                result.TopRep.Errors.Add("mesh gen left non-manifold edges");
            }

            if (result.TopRep.InconsistentWindingEdgeCount > 0)
            {
                result.TopRep.Errors.Add("mesh gen left mixed tri winding");
            }

            if (kind == SurfaceBodyKind.Projectile && !result.TopRep.IsClosed)
            {
                result.TopRep.Errors.Add("proj mesh needs to be closed for vol");
            }

            if (kind == SurfaceBodyKind.Projectile && result.TopRep.ConnectedComponentCount != 1)
            {
                result.TopRep.Errors.Add("proj mesh needs to be one connected piece");
            }

            result.TopRep.IsValid = result.TopRep.Errors.Count == 0;
        }

        // fix bad gen settings before using them
        static SurfaceGenerationSettings Sanitize(SurfaceGenerationSettings s)
        {
            if (s.MaximumFaceCount <= 0)
            {
                s.MaximumFaceCount = SurfaceGenerationSettings.Default.MaximumFaceCount;
            }

            if (!Finite(s.WeldTolerance) || s.WeldTolerance < 0)
            {
                s.WeldTolerance = 0;
            }

            if (!Finite(s.RegionRadius) || s.RegionRadius < 0)
            {
                s.RegionRadius = 0;
            }

            if (!Finite(s.GuardBandWidth) || s.GuardBandWidth < 0)
            {
                s.GuardBandWidth = 0;
            }

            s.Material = s.Material.Valid();
            return s;
        }

        // merge nearby verts and record their new ids
        static bool WeldVertices(Vec3d[] source, double tolerance, List<Vec3d> output, out int[] remap, SurfaceGenerationResult result)
        {
            Dictionary<CellKey, List<int>> buckets = new Dictionary<CellKey, List<int>>();
            remap = new int[source.Length];
            double toleranceSq = tolerance * tolerance;
            for (int i = 0; i < source.Length; i++)
            {
                Vec3d p = source[i];
                if (!Finite(p.X) || !Finite(p.Y) || !Finite(p.Z))
                {
                    result.Error = "input vert " + i + " has a non-finite pos";
                    return false;
                }
                CellKey cell;
                try
                {
                    cell = CellKey.From(p, tolerance);
                }
                catch (OverflowException) { result.Error = "mesh pos out of weld range"; return false; }
                int match = -1;
                for (int x = -1; x <= 1 && match < 0; x++)
                {
                    for (int y = -1; y <= 1 && match < 0; y++)
                    {
                        for (int z = -1; z <= 1 && match < 0; z++)
                        {
                            List<int> candidates;
                            if (!buckets.TryGetValue(new CellKey(cell.X + x, cell.Y + y, cell.Z + z), out candidates))
                            {
                                continue;
                            }

                            for (int c = 0; c < candidates.Count; c++)
                            {
                                if ((output[candidates[c]] - p).SqrLength <= toleranceSq)
                                {
                                    match = candidates[c];
                                    break;
                                }
                            }
                        }
                    }
                }

                if (match >= 0)
                {
                    remap[i] = match;
                    continue;
                }
                int index = output.Count;
                output.Add(p);
                remap[i] = index;
                List<int> bucket;
                if (!buckets.TryGetValue(cell, out bucket))
                {
                    bucket = new List<int>();
                    buckets.Add(cell, bucket);
                }
                bucket.Add(index);
            }
            return true;
        }

        // collect unique edges over the spacing limit
        static List<EdgeKey> FindLongEdges(List<WorkFace> faces, List<Vec3d> vertices, double spacing)
        {
            HashSet<EdgeKey> unique = new HashSet<EdgeKey>();
            List<EdgeKey> longEdges = new List<EdgeKey>();
            double spacingSq = spacing * spacing;
            for (int i = 0; i < faces.Count; i++)
            {
                WorkFace f = faces[i];
                AddIfLong(new EdgeKey(f.A, f.B), vertices, spacingSq, unique, longEdges);
                AddIfLong(new EdgeKey(f.B, f.C), vertices, spacingSq, unique, longEdges);
                AddIfLong(new EdgeKey(f.C, f.A), vertices, spacingSq, unique, longEdges);
            }
            longEdges.Sort(EdgeKey.Compare);
            return longEdges;
        }

        // shortest path along mesh edges starting near the hit
        static double[] CalculateSurfaceDistances(List<Vec3d> vertices, List<WorkFace> faces, Vec3d centre)
        {
            List<WeightedNeighbor>[] adjacency = new List<WeightedNeighbor>[vertices.Count];
            int seedFace = -1;
            double closestSq = double.PositiveInfinity;
            for (int i = 0; i < faces.Count; i++)
            {
                WorkFace face = faces[i];
                Vec3d closest = ClosestPointOnTriangle(centre, vertices[face.A], vertices[face.B], vertices[face.C]);
                double sq = (closest - centre).SqrLength;
                if (sq < closestSq)
                {
                    closestSq = sq;
                    seedFace = i;
                }
                AddNeighbor(adjacency, face.A, face.B, vertices);
                AddNeighbor(adjacency, face.B, face.C, vertices);
                AddNeighbor(adjacency, face.C, face.A, vertices);
            }
            double[] distances = new double[vertices.Count];
            for (int i = 0; i < distances.Length; i++)
            {
                distances[i] = double.PositiveInfinity;
            }

            if (seedFace < 0)
            {
                return distances;
            }

            WorkFace seed = faces[seedFace];
            SeedDistance(seed.A, centre, vertices, distances);
            SeedDistance(seed.B, centre, vertices, distances);
            SeedDistance(seed.C, centre, vertices, distances);
            DistanceHeap heap = new DistanceHeap();
            heap.Push(seed.A, distances[seed.A]);
            heap.Push(seed.B, distances[seed.B]);
            heap.Push(seed.C, distances[seed.C]);
            while (heap.Count > 0)
            {
                int node;
                double distance;
                heap.Pop(out node, out distance);
                if (distance > distances[node])
                {
                    continue;
                }

                List<WeightedNeighbor> neighbors = adjacency[node];
                if (neighbors == null)
                {
                    continue;
                }

                for (int i = 0; i < neighbors.Count; i++)
                {
                    WeightedNeighbor next = neighbors[i];
                    double candidate = distance + next.Length;
                    if (candidate >= distances[next.Index])
                    {
                        continue;
                    }

                    distances[next.Index] = candidate;
                    heap.Push(next.Index, candidate);
                }
            }
            return distances;
        }

        // start a node with its direct dist from the hit
        static void SeedDistance(int index, Vec3d centre, List<Vec3d> vertices, double[] distances)
        {
            distances[index] = (vertices[index] - centre).Length;
        }

        // add both ways along an edge for the dist search
        static void AddNeighbor(List<WeightedNeighbor>[] adjacency, int a, int b, List<Vec3d> vertices)
        {
            double length = (vertices[a] - vertices[b]).Length;
            if (adjacency[a] == null)
            {
                adjacency[a] = new List<WeightedNeighbor>();
            }

            if (adjacency[b] == null)
            {
                adjacency[b] = new List<WeightedNeighbor>();
            }

            adjacency[a].Add(new WeightedNeighbor(b, length));
            adjacency[b].Add(new WeightedNeighbor(a, length));
        }

        // add an edge once if its len needs a split
        static void AddIfLong(EdgeKey edge, List<Vec3d> vertices, double spacingSq, HashSet<EdgeKey> unique, List<EdgeKey> output)
        {
            if (!unique.Add(edge) || (vertices[edge.A] - vertices[edge.B]).SqrLength <= spacingSq)
            {
                return;
            }

            output.Add(edge);
        }

        // split a tri at the chosen edge midpts and keep its winding
        internal static void SplitFace(WorkFace f, Dictionary<EdgeKey, int> mids, List<WorkFace> output)
        {
            int mab, mbc, mca;
            bool ab = mids.TryGetValue(new EdgeKey(f.A, f.B), out mab);
            bool bc = mids.TryGetValue(new EdgeKey(f.B, f.C), out mbc);
            bool ca = mids.TryGetValue(new EdgeKey(f.C, f.A), out mca);
            int count = (ab ? 1 : 0) + (bc ? 1 : 0) + (ca ? 1 : 0);
            if (count == 0)
            {
                output.Add(f);
                return;
            }
            if (count == 1)
            {
                if (ab)
                {
                    output.Add(new WorkFace(f.A, mab, f.C));
                    output.Add(new WorkFace(mab, f.B, f.C));
                }
                else if (bc)
                {
                    output.Add(new WorkFace(f.B, mbc, f.A));
                    output.Add(new WorkFace(mbc, f.C, f.A));
                }
                else
                {
                    output.Add(new WorkFace(f.C, mca, f.B));
                    output.Add(new WorkFace(mca, f.A, f.B));
                }
                return;
            }
            if (count == 2)
            {
                if (ab && bc)
                {
                    output.Add(new WorkFace(f.A, mab, mbc));
                    output.Add(new WorkFace(f.A, mbc, f.C));
                    output.Add(new WorkFace(mab, f.B, mbc));
                }
                else if (ab && ca)
                {
                    output.Add(new WorkFace(f.A, mab, mca));
                    output.Add(new WorkFace(mab, f.B, mca));
                    output.Add(new WorkFace(f.B, f.C, mca));
                }
                else
                {
                    output.Add(new WorkFace(f.C, mca, mbc));
                    output.Add(new WorkFace(f.A, f.B, mbc));
                    output.Add(new WorkFace(f.A, mbc, mca));
                }
                return;
            }
            output.Add(new WorkFace(f.A, mab, mca));
            output.Add(new WorkFace(mab, f.B, mbc));
            output.Add(new WorkFace(mca, mbc, f.C));
            output.Add(new WorkFace(mab, mbc, mca));
        }

        // pack used verts into nodes then build edges, faces and bend data
        static SurfaceBody BuildBody(List<Vec3d> vertices, List<WorkFace> workFaces, SurfaceGenerationSettings settings, SurfaceTopRep rep, double[] surfaceDistances, out int[] remap)
        {
            bool[] used = new bool[vertices.Count];
            for (int i = 0; i < workFaces.Count; i++)
            {
                used[workFaces[i].A] = used[workFaces[i].B] = used[workFaces[i].C] = true;
            }
            remap = new int[vertices.Count];
            List<SurfaceNode> nodes = new List<SurfaceNode>();
            for (int i = 0; i < vertices.Count; i++)
            {
                remap[i] = -1;
                if (!used[i])
                {
                    continue;
                }

                remap[i] = nodes.Count;
                Vec3d p = vertices[i];
                double distance = surfaceDistances == null ? double.PositiveInfinity : surfaceDistances[i];
                nodes.Add(new SurfaceNode { Pos = p, PrevPos = p, RestPos = p, Velocity = new Vec3d(0, 0, 0), Mass = 1, InverseMass = 1, Kind = SurfaceNodeKind.Movable, DistanceFromImpact = distance, InAffectedRegion = distance <= settings.RegionRadius });
            }

            SurfaceFace[] faces = new SurfaceFace[workFaces.Count];
            Dictionary<EdgeKey, EdgeUse> edgeMap = new Dictionary<EdgeKey, EdgeUse>();
            for (int i = 0; i < workFaces.Count; i++)
            {
                WorkFace f = workFaces[i];
                int a = remap[f.A], b = remap[f.B], c = remap[f.C];
                faces[i] = new SurfaceFace { A = a, B = b, C = c, AdjacentFaceAB = -1, AdjacentFaceBC = -1, AdjacentFaceCA = -1, RestArea = TriangleArea(vertices[f.A], vertices[f.B], vertices[f.C]) };
                AddEdgeUse(edgeMap, a, b, i);
                AddEdgeUse(edgeMap, b, c, i);
                AddEdgeUse(edgeMap, c, a, i);
            }

            List<SurfaceEdge> edges = new List<SurfaceEdge>(edgeMap.Count);
            List<SurfaceBendingConstraint> bending = new List<SurfaceBendingConstraint>();
            HashSet<int> boundaryNodes = new HashSet<int>();
            foreach (KeyValuePair<EdgeKey, EdgeUse> pair in edgeMap)
            {
                EdgeKey key = pair.Key;
                EdgeUse use = pair.Value;
                SurfaceEdge edge = new SurfaceEdge
                {
                    A = key.A,
                    B = key.B,
                    RestLength = (nodes[key.A].Pos - nodes[key.B].Pos).Length,
                    StretchStiffness = settings.Material.StretchStiffness,
                    AdjacentFace0 = use.Face0,
                    AdjacentFace1 = use.FaceCount > 1 ? use.Face1 : -1,
                    AdjacentFaceCount = use.FaceCount
                };
                edges.Add(edge);
                if (use.FaceCount == 1)
                {
                    boundaryNodes.Add(key.A);
                    boundaryNodes.Add(key.B);
                }
                if (use.FaceCount == 2)
                {
                    SetAdjacent(ref faces[use.Face0], key.A, key.B, use.Face1);
                    SetAdjacent(ref faces[use.Face1], key.A, key.B, use.Face0);
                    int oppositeA = OppositeVertex(faces[use.Face0], key.A, key.B);
                    int oppositeB = OppositeVertex(faces[use.Face1], key.A, key.B);
                    if (oppositeA >= 0 && oppositeB >= 0)
                    {
                        double restDistance = (nodes[oppositeA].Pos - nodes[oppositeB].Pos).Length;
                        bending.Add(new SurfaceBendingConstraint
                        {
                            EdgeA = key.A,
                            EdgeB = key.B,
                            OppositeA = oppositeA,
                            OppositeB = oppositeB,
                            FaceA = use.Face0,
                            FaceB = use.Face1,
                            RestOppositeDistance = restDistance,
                            BendStiffness = settings.Material.BendStiffness
                        });
                    }
                }
            }
            edges.Sort(delegate (SurfaceEdge a, SurfaceEdge b)
            {
                int c = a.A.CompareTo(b.A);
                return c != 0 ? c : a.B.CompareTo(b.B);
            });
            bending.Sort(delegate (SurfaceBendingConstraint a, SurfaceBendingConstraint b)
            {
                int c = a.EdgeA.CompareTo(b.EdgeA);
                return c != 0 ? c : a.EdgeB.CompareTo(b.EdgeB);
            });

            int[] perimeter = new int[boundaryNodes.Count];
            boundaryNodes.CopyTo(perimeter);
            Array.Sort(perimeter);
            for (int i = 0; i < perimeter.Length; i++)
            {
                SurfaceNode node = nodes[perimeter[i]];
                if (settings.Kind == SurfaceBodyKind.Target)
                {
                    node.Kind = SurfaceNodeKind.Anchor;
                    node.InverseMass = 0;
                }
                nodes[perimeter[i]] = node;
            }
            return new SurfaceBody
            {
                Kind = settings.Kind,
                Nodes = nodes.ToArray(),
                Edges = edges.ToArray(),
                Faces = faces,
                BendingConstraints = bending.ToArray(),
                PerimeterNodeIndices = perimeter,
                AffectedRegionRadius = settings.RegionRadius,
                GuardBandWidth = settings.GuardBandWidth,
                SimSpacing = settings.Spacing,
                Material = settings.Material,
                HasRestVolume = false,
                RestVolume = 0
            };
        }

        // check connected parts, winding, edge use and patch rim
        static void ValidateTopology(SurfaceBody body, SurfaceTopRep rep, SurfaceBodyKind kind)
        {
            bool[] components = new bool[body.Faces.Length];
            Queue<int> queue = new Queue<int>();
            for (int start = 0; start < components.Length; start++)
            {
                if (components[start])
                {
                    continue;
                }

                rep.ConnectedComponentCount++;
                components[start] = true;
                queue.Enqueue(start);
                while (queue.Count > 0)
                {
                    int faceIndex = queue.Dequeue();
                    SurfaceFace f = body.Faces[faceIndex];
                    Enqueue(f.AdjacentFaceAB, components, queue);
                    Enqueue(f.AdjacentFaceBC, components, queue);
                    Enqueue(f.AdjacentFaceCA, components, queue);
                }
            }

            rep.BoundaryEdgeCount = 0;
            rep.NonManifoldEdgeCount = 0;
            rep.InconsistentWindingEdgeCount = 0;
            Dictionary<EdgeKey, EdgeUse> uses = new Dictionary<EdgeKey, EdgeUse>();
            for (int i = 0; i < body.Faces.Length; i++)
            {
                SurfaceFace f = body.Faces[i];
                AddEdgeUse(uses, f.A, f.B, i);
                AddEdgeUse(uses, f.B, f.C, i);
                AddEdgeUse(uses, f.C, f.A, i);
            }
            foreach (KeyValuePair<EdgeKey, EdgeUse> pair in uses)
            {
                EdgeUse use = pair.Value;
                if (use.FaceCount == 1)
                {
                    rep.BoundaryEdgeCount++;
                }
                else if (use.FaceCount > 2)
                {
                    rep.NonManifoldEdgeCount++;
                }
                else if (use.DirectionBalance != 0)
                {
                    rep.InconsistentWindingEdgeCount++;
                }
            }
            rep.IsClosed = rep.BoundaryEdgeCount == 0 && rep.NonManifoldEdgeCount == 0 && body.Faces.Length > 0;
            if (kind == SurfaceBodyKind.Target && rep.BoundaryEdgeCount == 0)
            {
                rep.TargetRimFailed = true;
                rep.Warnings.Add("no patch rim, check if patchRadius covers the whole mesh");
            }
            if (kind == SurfaceBodyKind.Target && rep.BoundaryEdgeCount > 0)
            {
                int[] degree = new int[body.Nodes.Length];
                for (int i = 0; i < body.Edges.Length; i++)
                {
                    if (body.Edges[i].AdjacentFaceCount == 1)
                    {
                        degree[body.Edges[i].A]++;
                        degree[body.Edges[i].B]++;
                    }
                }

                for (int i = 0; i < degree.Length; i++)
                {
                    if (degree[i] != 0 && degree[i] != 2)
                    {
                        rep.TargetRimFailed = true;
                        rep.Errors.Add("tgt rim splits or stops at node " + i + ".");
                        break;
                    }
                }
            }
        }

        // visit each valid face at most once
        static void Enqueue(int index, bool[] seen, Queue<int> queue)
        {
            if (index >= 0 && !seen[index])
            {
                seen[index] = true;
                queue.Enqueue(index);
            }
        }

        // walk shared edges and flip tris to make winding consistent
        static bool RepairWinding(List<WorkFace> faces, SurfaceTopRep rep)
        {
            Dictionary<EdgeKey, EdgeUse> edgeUses = new Dictionary<EdgeKey, EdgeUse>();
            for (int i = 0; i < faces.Count; i++)
            {
                WorkFace f = faces[i];
                AddEdgeUse(edgeUses, f.A, f.B, i);
                AddEdgeUse(edgeUses, f.B, f.C, i);
                AddEdgeUse(edgeUses, f.C, f.A, i);
            }
            List<OrientationLink>[] links = new List<OrientationLink>[faces.Count];
            foreach (KeyValuePair<EdgeKey, EdgeUse> pair in edgeUses)
            {
                EdgeUse use = pair.Value;
                if (use.FaceCount != 2)
                {
                    continue;
                }

                bool mustFlip = use.DirectionBalance != 0;
                if (links[use.Face0] == null)
                {
                    links[use.Face0] = new List<OrientationLink>();
                }

                if (links[use.Face1] == null)
                {
                    links[use.Face1] = new List<OrientationLink>();
                }

                links[use.Face0].Add(new OrientationLink(use.Face1, mustFlip));
                links[use.Face1].Add(new OrientationLink(use.Face0, mustFlip));
            }
            sbyte[] flip = new sbyte[faces.Count];
            for (int i = 0; i < flip.Length; i++)
            {
                flip[i] = -1;
            }

            Queue<int> queue = new Queue<int>();
            for (int root = 0; root < faces.Count; root++)
            {
                if (flip[root] >= 0)
                {
                    continue;
                }

                flip[root] = 0;
                queue.Enqueue(root);
                while (queue.Count > 0)
                {
                    int current = queue.Dequeue();
                    List<OrientationLink> adjacent = links[current];
                    if (adjacent == null)
                    {
                        continue;
                    }

                    for (int j = 0; j < adjacent.Count; j++)
                    {
                        OrientationLink link = adjacent[j];
                        sbyte required = (sbyte)(flip[current] ^ (link.MustFlip ? 1 : 0));
                        if (flip[link.Face] < 0)
                        {
                            flip[link.Face] = required;
                            queue.Enqueue(link.Face);
                        }
                        else if (flip[link.Face] != required)
                        {
                            return false;
                        }
                    }
                }
            }
            for (int i = 0; i < faces.Count; i++)
            {
                if (flip[i] == 0)
                {
                    continue;
                }

                WorkFace f = faces[i];
                int swap = f.B;
                f.B = f.C;
                f.C = swap;
                faces[i] = f;
                rep.ReorientedFaceCount++;
            }
            return true;
        }

        // track what faces use this edge and which way it runs
        static void AddEdgeUse(Dictionary<EdgeKey, EdgeUse> map, int from, int to, int face)
        {
            EdgeKey key = new EdgeKey(from, to);
            EdgeUse use;
            if (!map.TryGetValue(key, out use))
            {
                use = new EdgeUse();
            }

            if (use.FaceCount == 0)
            {
                use.Face0 = face;
            }
            else if (use.FaceCount == 1)
            {
                use.Face1 = face;
            }

            use.FaceCount++;
            use.DirectionBalance += from < to ? 1 : -1;
            map[key] = use;
        }

        // save the neighbouring face on the right edge slot
        static void SetAdjacent(ref SurfaceFace face, int a, int b, int adjacent)
        {
            if ((face.A == a && face.B == b) || (face.A == b && face.B == a))
            {
                face.AdjacentFaceAB = adjacent;
            }
            else if ((face.B == a && face.C == b) || (face.B == b && face.C == a))
            {
                face.AdjacentFaceBC = adjacent;
            }
            else
            {
                face.AdjacentFaceCA = adjacent;
            }
        }

        // get the corner outside the given edge
        static int OppositeVertex(SurfaceFace face, int edgeA, int edgeB)
        {
            if (face.A != edgeA && face.A != edgeB)
            {
                return face.A;
            }

            if (face.B != edgeA && face.B != edgeB)
            {
                return face.B;
            }

            if (face.C != edgeA && face.C != edgeB)
            {
                return face.C;
            }

            return -1;
        }

        // get closest pt on a tri from a pos
        static Vec3d ClosestPointOnTriangle(Vec3d p, Vec3d a, Vec3d b, Vec3d c)
        {
            Vec3d ab = b - a, ac = c - a, ap = p - a;
            double d1 = Vec3d.Dot(ab, ap), d2 = Vec3d.Dot(ac, ap);
            if (d1 <= 0 && d2 <= 0)
            {
                return a;
            }

            Vec3d bp = p - b;
            double d3 = Vec3d.Dot(ab, bp), d4 = Vec3d.Dot(ac, bp);
            if (d3 >= 0 && d4 <= d3)
            {
                return b;
            }

            double vc = d1 * d4 - d3 * d2;
            if (vc <= 0 && d1 >= 0 && d3 <= 0)
            {
                return a + ab * (d1 / (d1 - d3));
            }

            Vec3d cp = p - c;
            double d5 = Vec3d.Dot(ab, cp), d6 = Vec3d.Dot(ac, cp);
            if (d6 >= 0 && d5 <= d6)
            {
                return c;
            }

            double vb = d5 * d2 - d1 * d6;
            if (vb <= 0 && d2 >= 0 && d6 <= 0)
            {
                return a + ac * (d2 / (d2 - d6));
            }

            double va = d3 * d6 - d5 * d4;
            if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0)
            {
                return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
            }

            double denominator = 1.0 / (va + vb + vc);
            double v = vb * denominator, w = vc * denominator;
            return a + ab * v + ac * w;
        }
        static double TriangleArea(Vec3d a, Vec3d b, Vec3d c)
        {
            return Vec3d.Cross(b - a, c - a).Length * 0.5;
        }
        static bool Finite(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        // store the error in the result and top rep
        static SurfaceGenerationResult Fail(SurfaceGenerationResult result, string error)
        {
            result.Error = error;
            result.TopRep.IsValid = false;
            result.TopRep.Errors.Add(error);
            return result;
        }

        internal struct WorkFace
        {
            public int A, B, C; public WorkFace(int a, int b, int c)
            {
                A = a;
                B = b;
                C = c;
            }
        }
        struct OrientationLink
        {
            public int Face;
            public bool MustFlip;
            public OrientationLink(int face, bool mustFlip)
            {
                Face = face;
                MustFlip = mustFlip;
            }
        }
        struct WeightedNeighbor
        {
            public int Index; public double Length;
            public WeightedNeighbor(int index, double length)
            {
                Index = index;
                Length = length;
            }
        }
        class DistanceHeap
        {
            readonly List<HeapItem> m_Items = new List<HeapItem>();
            public int Count
            {
                get
                {
                    return m_Items.Count;
                }
            }

            // add a node and dist to the min heap
            public void Push(int node, double distance)
            {
                int i = m_Items.Count;
                m_Items.Add(new HeapItem(node, distance));
                while (i > 0)
                {
                    int parent = (i - 1) / 2;
                    if (m_Items[parent].Distance <= distance)
                    {
                        break;
                    }

                    m_Items[i] = m_Items[parent];
                    i = parent;
                }
                m_Items[i] = new HeapItem(node, distance);
            }

            // get the node with the smallest queued dist
            public void Pop(out int node, out double distance)
            {
                HeapItem root = m_Items[0], last = m_Items[m_Items.Count - 1];
                m_Items.RemoveAt(m_Items.Count - 1);
                if (m_Items.Count > 0)
                {
                    int i = 0;
                    while (true)
                    {
                        int left = i * 2 + 1;
                        if (left >= m_Items.Count)
                        {
                            break;
                        }

                        int right = left + 1, child = right < m_Items.Count && m_Items[right].Distance < m_Items[left].Distance ? right : left;
                        if (m_Items[child].Distance >= last.Distance)
                        {
                            break;
                        }

                        m_Items[i] = m_Items[child];
                        i = child;
                    }
                    m_Items[i] = last;
                }
                node = root.Node;
                distance = root.Distance;
            }
        }
        struct HeapItem
        {
            public int Node; public double Distance;
            public HeapItem(int node, double distance)
            {
                Node = node;
                Distance = distance;
            }
        }
        struct EdgeUse
        {
            public int Face0, Face1, FaceCount, DirectionBalance;
        }
        internal struct EdgeKey : IEquatable<EdgeKey>
        {
            public readonly int A, B;

            // sort the ends so both faces share one key
            public EdgeKey(int a, int b)
            {
                if (a < b)
                {
                    A = a;
                    B = b;
                }
                else
                {
                    A = b;
                    B = a;
                }
            }
            public bool Equals(EdgeKey other)
            {
                return A == other.A && B == other.B;
            }
            public override bool Equals(object obj)
            {
                return obj is EdgeKey && Equals((EdgeKey)obj);
            }
            public override int GetHashCode()
            {
                unchecked
                {
                    return A * 73856093 ^ B * 19349663;
                }
            }
            public static int Compare(EdgeKey a, EdgeKey b)
            {
                int c = a.A.CompareTo(b.A);
                return c != 0 ? c : a.B.CompareTo(b.B);
            }
        }
        struct CellKey : IEquatable<CellKey>
        {
            public readonly long X, Y, Z;
            public CellKey(long x, long y, long z)
            {
                X = x;
                Y = y;
                Z = z;
            }

            // map a pos to the grid used for welding
            public static CellKey From(Vec3d p, double size)
            {
                return new CellKey(ToCell(p.X, size), ToCell(p.Y, size), ToCell(p.Z, size));
            }
            static long ToCell(double value, double size)
            {
                double cell = Math.Floor(value / size);
                if (cell < long.MinValue || cell > long.MaxValue)
                {
                    throw new OverflowException();
                }

                return (long)cell;
            }
            public bool Equals(CellKey other)
            {
                return X == other.X && Y == other.Y && Z == other.Z;
            }
            public override bool Equals(object obj)
            {
                return obj is CellKey && Equals((CellKey)obj);
            }
            public override int GetHashCode()
            {
                unchecked
                {
                    return ((int)X * 73856093) ^ ((int)Y * 19349663) ^ ((int)Z * 83492791);
                }
            }
        }
    }

}
