using System;
using Ballistics.Core;
using UnityEngine;

namespace Ballistic.MSS
{
    internal static class SurfaceImpactBodies
    {
        // copy mutable arrays so each shot starts fresh
        internal static SurfaceBody CloneBody(SurfaceBody source)
        {
            return new SurfaceBody
            {
                Kind = source.Kind,
                Nodes = (SurfaceNode[])source.Nodes.Clone(),
                Edges = (SurfaceEdge[])source.Edges.Clone(),
                Faces = (SurfaceFace[])source.Faces.Clone(),
                BendingConstraints = (SurfaceBendingConstraint[])source.BendingConstraints.Clone(),
                PerimeterNodeIndices = (int[])source.PerimeterNodeIndices.Clone(),
                VirtualBoundaryPos = (Vec3d[])source.VirtualBoundaryPos.Clone(),
                VirtualBoundaryTriangles = (int[])source.VirtualBoundaryTriangles.Clone(),
                AffectedRegionRadius = source.AffectedRegionRadius,
                GuardBandWidth = source.GuardBandWidth,
                SimSpacing = source.SimSpacing,
                Material = source.Material,
                RestVolume = source.RestVolume,
                TotalMass = source.TotalMass,
                RestSignedVolume = source.RestSignedVolume,
                ImpactDir = source.ImpactDir,
                HasRestVolume = source.HasRestVolume,
                UsesInteriorCap = source.UsesInteriorCap
            };
        }

        // line up the proj with the shot and convert to tgt sim units
        internal static void PlaceProjectile(SurfaceBody body, SurfaceMeshBuild build, Vector3 impactWorld,
            float commonUnitsPerSim, Quaternion projectileAlignment, Vector3 projectileTranslation)
        {
            // old sim unit size over new sim unit size
            double metricScale = build.UnityUnitsPerSimUnit / Math.Max(1e-8f, commonUnitsPerSim);
            for (int i = 0; i < body.Nodes.Length; i++)
            {
                SurfaceNode node = body.Nodes[i];
                node.Pos = ConvertPosition(node.Pos, build, impactWorld, commonUnitsPerSim, projectileAlignment, projectileTranslation);
                node.RestPos = ConvertPosition(node.RestPos, build, impactWorld, commonUnitsPerSim, projectileAlignment, projectileTranslation);
                node.PrevPos = ConvertPosition(node.PrevPos, build, impactWorld, commonUnitsPerSim, projectileAlignment, projectileTranslation);
                Vector3 velocityUnity = ToVector(node.Velocity) * build.UnityUnitsPerSimUnit;
                node.Velocity = ToVec(projectileAlignment * velocityUnity) * (1.0 / commonUnitsPerSim);
                node.Mass *= metricScale * metricScale * metricScale;
                node.InverseMass = node.Anchored || node.Mass <= 1e-20 ? 0 : 1.0 / node.Mass;
                body.Nodes[i] = node;
            }
            for (int i = 0; i < body.VirtualBoundaryPos.Length; i++)
            {
                body.VirtualBoundaryPos[i] = ConvertPosition(body.VirtualBoundaryPos[i], build, impactWorld, commonUnitsPerSim,
                                projectileAlignment, projectileTranslation);
            }

            for (int i = 0; i < body.Edges.Length; i++)
            {
                SurfaceEdge edge = body.Edges[i];
                edge.RestLength *= metricScale;
                body.Edges[i] = edge;
            }
            for (int i = 0; i < body.BendingConstraints.Length; i++)
            {
                SurfaceBendingConstraint bend = body.BendingConstraints[i];
                bend.RestOppositeDistance *= metricScale;
                body.BendingConstraints[i] = bend;
            }
            for (int i = 0; i < body.Faces.Length; i++)
            {
                SurfaceFace face = body.Faces[i];
                face.RestArea *= metricScale * metricScale;
                body.Faces[i] = face;
            }
            body.SimSpacing *= metricScale;
            body.AffectedRegionRadius *= metricScale;
            body.GuardBandWidth *= metricScale;
            body.RestVolume *= metricScale * metricScale * metricScale;
            body.RestSignedVolume *= metricScale * metricScale * metricScale;
            body.TotalMass *= metricScale * metricScale * metricScale;
            body.ImpactDir = Normalize(ToVec(ToVector(body.ImpactDir)));
        }

        // rotate and shift proj then return pos in shared coords
        static Vec3d ConvertPosition(Vec3d position, SurfaceMeshBuild build, Vector3 impactWorld, float commonUnitsPerSim,
            Quaternion projectileAlignment, Vector3 projectileTranslation)
        {
            Vector3 world = build.OriginWorld + ToVector(position) * build.UnityUnitsPerSimUnit;
            world = build.OriginWorld + projectileAlignment * (world - build.OriginWorld) + projectileTranslation;
            return ToVec(world - impactWorld) * (1.0 / commonUnitsPerSim);
        }

        // convert vec type only
        static Vec3d ToVec(Vector3 v) => new Vec3d(v.x, v.y, v.z);
        static Vector3 ToVector(Vec3d v) => new Vector3((float)v.X, (float)v.Y, (float)v.Z);

        // unit dir with a zero check
        static Vec3d Normalize(Vec3d value) => value.Length > 1e-12 ? value * (1.0 / value.Length) : default;
    }
}
