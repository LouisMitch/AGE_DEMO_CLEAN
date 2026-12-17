using System;
using System.Collections.Generic;
using Ballistics.Core;

namespace Ballistic.MSS
{
    // get rest vol and split the mass across surface nodes
    public static class SurfaceVolumeInitializer
    {
        const double Epsilon = 1e-10;

        // measure vol of the closed proj and set node masses
        public static bool InitializeProjectile(SurfaceBody body, out string error)
        {
            error = null;
            if (body == null || body.Kind != SurfaceBodyKind.Projectile)
            {
                error = "missing proj body";
                return false;
            }
            if (body.Faces.Length == 0 || body.PerimeterNodeIndices.Length != 0)
            {
                error = "proj mesh has open edges, can't get vol";
                return false;
            }
            double signed = SurfaceVolume(body.Nodes, body.Faces);
            if (!Finite(signed) || Math.Abs(signed) <= Epsilon)
            {
                error = "proj signed vol is 0 or bad";
                return false;
            }
            body.RestVolume = Math.Abs(signed);
            body.RestSignedVolume = signed;
            body.HasRestVolume = true;
            DistributeMass(body);
            return true;
        }

        // close the tgt rim with a cap, default to the inward dir
        public static bool InitializeTarget(SurfaceBody body, SurfaceMeshData sourceMesh, out string error)
        {
            return InitializeTarget(body, sourceMesh, null, out error);
        }

        // optional shot dir for cap rays
        public static bool InitializeTarget(SurfaceBody body, SurfaceMeshData sourceMesh, Vec3d? volumeDirection, out string error)
        {
            return InitializeTarget(body, sourceMesh, volumeDirection, out error, out _);
        }

        // trace the rim, close the patch then init rest vol and mass
        internal static bool InitializeTarget(SurfaceBody body, SurfaceMeshData sourceMesh, Vec3d? volumeDirection,
            out string error, out bool capFailed)
        {
            error = null;
            capFailed = false;
            if (body == null || body.Kind != SurfaceBodyKind.Target)
            {
                error = "missing tgt body";
                return false;
            }
            if (sourceMesh == null || sourceMesh.Vertices == null || sourceMesh.Triangles == null || sourceMesh.Triangles.Length < 3)
            {
                error = "need the src tgt mesh to close the vol";
                return false;
            }
            if (body.PerimeterNodeIndices.Length < 3)
            {
                error = "no usable tgt rim";
                return false;
            }

            List<List<int>> loops;
            if (!BuildBoundaryLoops(body, out loops, out error))
            {
                return false;
            }

            Vec3d inwardDirection;
            if (!FindInteriorDirection(sourceMesh, default, volumeDirection, out inwardDirection))
            {
                error = "couldn't get inward dir at hit";
                return false;
            }
            Vec3d boundaryDirection = volumeDirection ?? inwardDirection;
            double directionLength = boundaryDirection.Length;
            if (!Finite(directionLength) || directionLength <= Epsilon ||
                Vec3d.Dot(boundaryDirection, inwardDirection) <= Epsilon * directionLength)
            {
                error = "vol dir needs to point into the mesh at hit";
                return false;
            }
            List<Vec3d> virtualPositions = new List<Vec3d>();
            List<int> virtualTriangles = new List<int>();

            // first rim node with no back hit, triggers the cap fallback
            int missedPerimeterNode = -1;
            for (int loopIndex = 0; loopIndex < loops.Count; loopIndex++)
            {
                List<int> loop = loops[loopIndex];
                Vec3d[] back = new Vec3d[loop.Count];
                for (int i = 0; i < loop.Count; i++)
                {
                    Vec3d front = body.Nodes[loop[i]].Pos;
                    if (!NearestRayHit(front, boundaryDirection, sourceMesh, out back[i]))
                    {
                        missedPerimeterNode = loop[i];
                        break;
                    }
                }
                if (missedPerimeterNode >= 0)
                {
                    break;
                }

                // offset of this loop in the virtual cap pts
                int backStart = virtualPositions.Count;
                for (int i = 0; i < back.Length; i++)
                {
                    virtualPositions.Add(back[i]);
                }

                Vec3d centre = new Vec3d(0, 0, 0);
                for (int i = 0; i < back.Length; i++)
                {
                    centre = centre + back[i];
                }

                centre = centre * (1.0 / back.Length);
                int centreIndex = virtualPositions.Count;
                virtualPositions.Add(centre);

                for (int i = 0; i < loop.Count; i++)
                {
                    int next = (i + 1) % loop.Count;
                    int frontA = loop[i], frontB = loop[next];
                    int backA = body.Nodes.Length + backStart + i, backB = body.Nodes.Length + backStart + next;

                    // Opposes the front boundary edge, then joins the static rear cap.
                    AddTriangle(virtualTriangles, frontB, frontA, backA);
                    AddTriangle(virtualTriangles, frontB, backA, backB);
                    AddTriangle(virtualTriangles, centreIndex + body.Nodes.Length, backB, backA);
                }
            }

            bool needsInteriorCap = missedPerimeterNode >= 0;
            if (needsInteriorCap)
            {
                string capError;
                if (loops.Count != 1)
                {
                    capError = "cap needs 1 rim loop, got " + loops.Count + ".";
                }
                else if (TryBuildInteriorCap(body, loops[0], sourceMesh, boundaryDirection, virtualPositions, virtualTriangles, out capError))
                {
                    capError = null;
                }

                if (capError != null)
                {
                    capFailed = true;
                    error = "no back hit from rim node " + missedPerimeterNode + ". " + capError;
                    return false;
                }
            }

            // cap tris use real node ids followed by virtual pt ids
            int[] boundaryTriangles = virtualTriangles.ToArray();
            SurfaceNode[] combinedNodes = new SurfaceNode[body.Nodes.Length + virtualPositions.Count];
            Array.Copy(body.Nodes, combinedNodes, body.Nodes.Length);
            for (int i = 0; i < virtualPositions.Count; i++)
            {
                combinedNodes[body.Nodes.Length + i] = new SurfaceNode { Pos = virtualPositions[i], RestPos = virtualPositions[i], PrevPos = virtualPositions[i], Mass = 0, InverseMass = 0, Kind = SurfaceNodeKind.Anchor };
            }

            double signedVolume = SurfaceVolume(combinedNodes, body.Faces, boundaryTriangles);
            if (!Finite(signedVolume) || Math.Abs(signedVolume) <= Epsilon)
            {
                error = "tgt vol is 0 or bad after closing the patch";
                return false;
            }
            body.ImpactDir = inwardDirection;
            body.UsesInteriorCap = needsInteriorCap;
            body.VirtualBoundaryPos = virtualPositions.ToArray();
            body.VirtualBoundaryTriangles = boundaryTriangles;
            body.RestVolume = Math.Abs(signedVolume);
            body.RestSignedVolume = signedVolume;
            body.HasRestVolume = true;
            DistributeMass(body);
            return true;
        }

        // try a few depths on the shot ray for a cap pt
        static bool TryBuildInteriorCap(SurfaceBody body, List<int> loop, SurfaceMeshData mesh,
            Vec3d direction, List<Vec3d> positions, List<int> triangles, out string error)
        {
            // At a corner some perimeter rays point out of the mesh. Join the boundary
            // to an interior point on the central ray in that case.
            Vec3d impact = new Vec3d(0, 0, 0);
            if (!NearestRayHit(impact, direction, mesh, out Vec3d exit))
            {
                error = "centre ray had no exit for cap pt";
                return false;
            }
            error = null;
            string firstObstruction = null;
            foreach (double depthFraction in InteriorCapDepthFractions)
            {
                Vec3d centre = exit * depthFraction;
                if (!IsInteriorCapVisible(body, loop, mesh, centre, out string obstruction))
                {
                    firstObstruction ??= obstruction;
                    continue;
                }

                positions.Clear();
                triangles.Clear();
                positions.Add(centre);
                for (int i = 0; i < loop.Count; i++)
                {
                    AddTriangle(triangles, loop[(i + 1) % loop.Count], loop[i], body.Nodes.Length);
                }

                return true;
            }

            error = "no clear cap after " + InteriorCapDepthFractions.Length +
                " depth tries on shot ray, first block: " + firstObstruction;
            return false;
        }

        static readonly double[] InteriorCapDepthFractions = { 0.5, 0.7, 0.3, 0.85, 0.15 };

        // check rim verts and edge midpts can reach the cap pt
        static bool IsInteriorCapVisible(SurfaceBody body, List<int> loop, SurfaceMeshData mesh, Vec3d centre, out string error)
        {
            for (int i = 0; i < loop.Count; i++)
            {
                Vec3d a = body.Nodes[loop[i]].Pos;
                Vec3d b = body.Nodes[loop[(i + 1) % loop.Count]].Pos;
                if (!CanJoinInterior(a, centre, mesh, out string obstruction))
                {
                    error = "capDepth=" + centre.Length.ToString("G4") + " sim, node " + loop[i] + " " + obstruction;
                    return false;
                }
                if (!CanJoinInterior((a + b) * 0.5, centre, mesh, out obstruction))
                {
                    error = "capDepth=" + centre.Length.ToString("G4") + " sim, edge mid nodes " +
                        loop[i] + " and " + loop[(i + 1) % loop.Count] + " " + obstruction;
                    return false;
                }
            }

            error = null;
            return true;
        }

        // reject a cap seg that hits the mesh before reaching its end
        static bool CanJoinInterior(Vec3d boundary, Vec3d centre, SurfaceMeshData mesh, out string obstruction)
        {
            Vec3d segment = centre - boundary;
            double length = segment.Length;
            if (length <= 1e-5)
            {
                obstruction = "too close to cap pt";
            }
            else if (NearestRayHit(boundary, segment, mesh, out Vec3d hit) && (hit - boundary).Length < length - 1e-5)
            {
                obstruction = "hits mesh again at " + (hit - boundary).Length.ToString("G4") +
                                " sim along " + length.ToString("G4") + " sim to cap";
            }
            else
            {
                obstruction = null;
            }

            return obstruction == null;
        }

        // split density times vol by each nodes share of surface area
        static void DistributeMass(SurfaceBody body)
        {
            double[] areaWeights = new double[body.Nodes.Length];
            double totalArea = 0;
            for (int i = 0; i < body.Faces.Length; i++)
            {
                SurfaceFace face = body.Faces[i];
                double area = face.RestArea;
                if (!Finite(area) || area <= 0)
                {
                    continue;
                }

                double share = area / 3.0;
                areaWeights[face.A] += share;
                areaWeights[face.B] += share;
                areaWeights[face.C] += share;
                totalArea += area;
            }
            body.TotalMass = body.RestVolume * body.Material.Valid().Density;
            if (totalArea <= Epsilon || body.TotalMass <= 0)
            {
                return;
            }

            for (int i = 0; i < body.Nodes.Length; i++)
            {
                SurfaceNode node = body.Nodes[i];
                node.Mass = body.TotalMass * areaWeights[i] / totalArea;
                node.InverseMass = node.Anchored || node.Mass <= Epsilon ? 0 : 1.0 / node.Mass;
                body.Nodes[i] = node;
            }
        }

        // signed vol for an already closed surface
        static double SurfaceVolume(SurfaceNode[] surfaceNodes, SurfaceFace[] faces)
        {
            return SurfaceVolume(surfaceNodes, faces, new int[0]);
        }

        // sum signed tetra vols from face and cap tris
        static double SurfaceVolume(SurfaceNode[] surfaceNodes, SurfaceFace[] faces, int[] extraTriangles)
        {
            double sixVolume = 0;
            for (int i = 0; i < faces.Length; i++)
            {
                SurfaceFace f = faces[i];
                sixVolume += Vec3d.Dot(surfaceNodes[f.A].Pos, Vec3d.Cross(surfaceNodes[f.B].Pos, surfaceNodes[f.C].Pos));
            }
            for (int i = 0; i + 2 < extraTriangles.Length; i += 3)
            {
                Vec3d a = Resolve(extraTriangles[i], surfaceNodes);
                Vec3d b = Resolve(extraTriangles[i + 1], surfaceNodes);
                Vec3d c = Resolve(extraTriangles[i + 2], surfaceNodes);
                sixVolume += Vec3d.Dot(a, Vec3d.Cross(b, c));
            }
            return sixVolume / 6.0;
        }

        // read a real or virtual pt from the combined list
        static Vec3d Resolve(int index, SurfaceNode[] combined)
        {
            return combined[index].Pos;
        }

        // append one tri to the flat idx list
        static void AddTriangle(List<int> indices, int a, int b, int c)
        {
            indices.Add(a);
            indices.Add(b);
            indices.Add(c);
        }

        // use closed-mesh winding to orient the face normal, then resolve edge ties with the shot dir
        internal static bool FindInteriorDirection(SurfaceMeshData mesh, Vec3d impactPoint,
            Vec3d? shotDir, out Vec3d inward)
        {
            Vec3d normal = default;
            double closestSq = double.PositiveInfinity;
            double signedSixVol = 0;
            for (int i = 0; i + 2 < mesh.Triangles.Length; i += 3)
            {
                int ia = mesh.Triangles[i], ib = mesh.Triangles[i + 1], ic = mesh.Triangles[i + 2];
                if (ia < 0 || ib < 0 || ic < 0 || ia >= mesh.Vertices.Length || ib >= mesh.Vertices.Length || ic >= mesh.Vertices.Length)
                {
                    continue;
                }

                Vec3d a = mesh.Vertices[ia], b = mesh.Vertices[ib], c = mesh.Vertices[ic];
                Vec3d faceNormal = Vec3d.Cross(b - a, c - a);
                if (faceNormal.SqrLength <= Epsilon * Epsilon)
                {
                    continue;
                }

                signedSixVol += Vec3d.Dot(a - impactPoint, faceNormal);
                Vec3d closest = ClosestPointOnTriangle(impactPoint, a, b, c);
                double sq = (closest - impactPoint).SqrLength;
                if (sq >= closestSq)
                {
                    continue;
                }

                closestSq = sq;
                normal = faceNormal;
            }
            double length = normal.Length;
            if (length <= Epsilon)
            {
                inward = default;
                return false;
            }
            normal = normal * (1.0 / length);
            if (Finite(signedSixVol) && Math.Abs(signedSixVol) > Epsilon)
            {
                double windingToInward = signedSixVol > 0 ? -1 : 1;
                inward = normal * windingToInward;
                if (!shotDir.HasValue)
                {
                    return true;
                }

                // at a seam choose the nearby face the ray most clearly enters
                Vec3d direction = shotDir.Value;
                double bestApproach = Vec3d.Dot(direction, inward);
                const double faceTieDistSq = 1e-10;
                for (int i = 0; i + 2 < mesh.Triangles.Length; i += 3)
                {
                    int ia = mesh.Triangles[i], ib = mesh.Triangles[i + 1], ic = mesh.Triangles[i + 2];
                    if (ia < 0 || ib < 0 || ic < 0 || ia >= mesh.Vertices.Length || ib >= mesh.Vertices.Length || ic >= mesh.Vertices.Length)
                    {
                        continue;
                    }

                    Vec3d a = mesh.Vertices[ia], b = mesh.Vertices[ib], c = mesh.Vertices[ic];
                    Vec3d faceNormal = Vec3d.Cross(b - a, c - a);
                    double faceLength = faceNormal.Length;
                    if (faceLength <= Epsilon)
                    {
                        continue;
                    }

                    Vec3d candidate = faceNormal * (windingToInward / faceLength);
                    double approach = Vec3d.Dot(direction, candidate);
                    if (approach <= bestApproach)
                    {
                        continue;
                    }

                    if ((ClosestPointOnTriangle(impactPoint, a, b, c) - impactPoint).SqrLength > closestSq + faceTieDistSq)
                    {
                        continue;
                    }

                    inward = candidate;
                    bestApproach = approach;
                }
                return true;
            }

            // if winding gives no reliable vol sign, fall back to the normal ray check
            Vec3d plusHit, minusHit;
            bool plus = NearestRayHit(impactPoint, normal, mesh, out plusHit);
            bool minus = NearestRayHit(impactPoint, normal * -1, mesh, out minusHit);
            if (!plus && !minus)
            {
                inward = new Vec3d(0, 0, 0);
                return false;
            }
            inward = !minus || (plus && (plusHit - impactPoint).Length < (minusHit - impactPoint).Length) ? normal : normal * -1;
            return true;
        }

        // nearest pt on a source tri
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

            double inverse = 1.0 / (va + vb + vc);
            return a + ab * (vb * inverse) + ac * (vc * inverse);
        }

        // first source tri hit beyond the start pt
        static bool NearestRayHit(Vec3d origin, Vec3d direction, SurfaceMeshData mesh, out Vec3d hit)
        {
            hit = new Vec3d(0, 0, 0);
            double directionLength = direction.Length;
            if (directionLength <= Epsilon)
            {
                return false;
            }

            direction = direction * (1.0 / directionLength);
            double nearest = double.PositiveInfinity;
            for (int i = 0; i + 2 < mesh.Triangles.Length; i += 3)
            {
                int ia = mesh.Triangles[i], ib = mesh.Triangles[i + 1], ic = mesh.Triangles[i + 2];
                if (ia < 0 || ib < 0 || ic < 0 || ia >= mesh.Vertices.Length || ib >= mesh.Vertices.Length || ic >= mesh.Vertices.Length)
                {
                    continue;
                }

                double distance;
                if (RayTriangle(origin, direction, mesh.Vertices[ia], mesh.Vertices[ib], mesh.Vertices[ic], out distance) && distance > 1e-5 && distance < nearest)
                {
                    nearest = distance;
                }
            }
            if (double.IsInfinity(nearest))
            {
                return false;
            }

            hit = origin + direction * nearest;
            return true;
        }

        // intersect ray and tri, the full overload also gives corner weights
        internal static bool RayTriangle(Vec3d origin, Vec3d direction, Vec3d a, Vec3d b, Vec3d c, out double distance)
        {
            return RayTriangle(origin, direction, a, b, c, out distance, out _, out _, 1e-9);
        }

        internal static bool RayTriangle(Vec3d origin, Vec3d direction, Vec3d a, Vec3d b, Vec3d c,
            out double distance, out double u, out double v, double edgeTolerance)
        {
            u = v = 0;
            Vec3d e1 = b - a, e2 = c - a, p = Vec3d.Cross(direction, e2);
            double det = Vec3d.Dot(e1, p);
            if (Math.Abs(det) < 1e-12)
            {
                distance = 0;
                return false;
            }
            double inv = 1.0 / det;
            Vec3d t = origin - a;
            u = Vec3d.Dot(t, p) * inv;
            if (u < -edgeTolerance || u > 1 + edgeTolerance)
            {
                distance = 0;
                return false;
            }
            Vec3d q = Vec3d.Cross(t, e1);
            v = Vec3d.Dot(direction, q) * inv;
            if (v < -edgeTolerance || u + v > 1 + edgeTolerance)
            {
                distance = 0;
                return false;
            }
            distance = Vec3d.Dot(e2, q) * inv;
            return distance > Epsilon;
        }

        // walk oriented rim edges into closed loops
        static bool BuildBoundaryLoops(SurfaceBody body, out List<List<int>> loops, out string error)
        {
            error = null;
            loops = new List<List<int>>();
            Dictionary<int, int> next = new Dictionary<int, int>();
            for (int i = 0; i < body.Edges.Length; i++)
            {
                SurfaceEdge edge = body.Edges[i];
                if (edge.AdjacentFaceCount != 1)
                {
                    continue;
                }

                SurfaceFace face = body.Faces[edge.AdjacentFace0];
                int from, to;
                if (!DirectedEdge(face, edge.A, edge.B, out from, out to))
                {
                    error = "couldn't get rim edge dir";
                    return false;
                }
                if (next.ContainsKey(from))
                {
                    error = "tgt rim splits at node " + from + ".";
                    return false;
                }
                next.Add(from, to);
            }
            HashSet<int> used = new HashSet<int>();
            foreach (KeyValuePair<int, int> entry in next)
            {
                if (used.Contains(entry.Key))
                {
                    continue;
                }

                List<int> loop = new List<int>();
                int current = entry.Key;
                do
                {
                    if (used.Contains(current) || !next.ContainsKey(current))
                    {
                        error = "tgt rim has an open or crossed loop";
                        return false;
                    }
                    used.Add(current);
                    loop.Add(current);
                    current = next[current];
                } while (current != entry.Key && loop.Count <= next.Count);
                if (current != entry.Key || loop.Count < 3)
                {
                    error = "bad tgt rim loop";
                    return false;
                }
                loops.Add(loop);
            }
            return loops.Count > 0;
        }

        // get edge order from the face winding
        static bool DirectedEdge(SurfaceFace f, int a, int b, out int from, out int to)
        {
            if (f.A == a && f.B == b || f.A == b && f.B == a)
            {
                from = f.A;
                to = f.B;
                return true;
            }
            if (f.B == a && f.C == b || f.B == b && f.C == a)
            {
                from = f.B;
                to = f.C;
                return true;
            }
            if (f.C == a && f.A == b || f.C == b && f.A == a)
            {
                from = f.C;
                to = f.A;
                return true;
            }
            from = to = -1;
            return false;
        }
        static bool Finite(double x)
        {
            return !double.IsNaN(x) && !double.IsInfinity(x);
        }
    }
}
