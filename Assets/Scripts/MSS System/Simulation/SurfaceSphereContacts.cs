using System;
using System.Collections.Generic;
using Ballistics.Core;

namespace Ballistic.MSS
{
    // sphere per proj node, contact margin per tgt node
    internal static class SurfaceSphereContacts
    {
        internal static double NodeRadius(SurfaceBody projectile) => projectile.SimSpacing * 0.5;

        internal static int Resolve(SurfaceBody projectile, IList<SurfaceBody> bodies, double radius,
            double thickness, SurfaceMaterial projectileMat, out bool hadContact, out Vec3d outward)
        {
            hadContact = false;
            outward = default;
            SurfaceNode[] projNodes = projectile.Nodes;
            if (projNodes.Length == 0 || radius <= 0)
            {
                return 0;
            }

            Vec3d min = projNodes[0].Pos, max = min;
            foreach (SurfaceNode node in projNodes)
            {
                Include(node.Pos, ref min, ref max);
            }

            double gap = radius + thickness;
            double gapSq = gap * gap;
            int impulses = 0;
            Vec3d impulseOutward = default;
            foreach (SurfaceBody target in bodies)
            {
                if (target.Kind != SurfaceBodyKind.Target)
                {
                    continue;
                }

                SurfaceMaterial targetMat = target.Material.Valid();
                double bounce = (projectileMat.Restitution + targetMat.Restitution) * 0.5;
                double friction = Math.Sqrt(projectileMat.Friction) * Math.Sqrt(targetMat.Friction);
                SurfaceNode[] tgtNodes = target.Nodes;
                for (int i = 0; i < tgtNodes.Length; i++)
                {
                    SurfaceNode tgt = tgtNodes[i];
                    if (Outside(tgt.Pos, min, max, gap))
                    {
                        continue;
                    }

                    double distSq = gapSq;
                    int nearest = FindNearest(projNodes, tgt, ref distSq);
                    if (nearest < 0)
                    {
                        continue;
                    }

                    SurfaceNode proj = projNodes[nearest];
                    hadContact = true;
                    impulses += ResolvePair(ref proj, ref tgt, gap, Math.Sqrt(distSq), bounce, friction,
                        ref outward, ref impulseOutward);
                    projNodes[nearest] = proj;
                    tgtNodes[i] = tgt;

                    // keep the bounds valid if a contact pushes a proj node out
                    Include(proj.Pos, ref min, ref max);
                }
            }

            if (impulseOutward.SqrLength > 1e-24)
            {
                outward = impulseOutward;
            }

            return impulses;
        }

        // one push per tgt node so overlapping proj spheres dont stack impulses
        static int FindNearest(SurfaceNode[] projNodes, SurfaceNode tgt, ref double distSq)
        {
            int nearest = -1;
            double tgtInvMass = InverseMass(tgt);
            for (int i = 0; i < projNodes.Length; i++)
            {
                SurfaceNode proj = projNodes[i];
                double candidateSq = (tgt.Pos - proj.Pos).SqrLength;
                if (candidateSq >= distSq || (tgtInvMass <= 0 && InverseMass(proj) <= 0))
                {
                    continue;
                }

                distSq = candidateSq;
                nearest = i;
            }

            return nearest;
        }

        static int ResolvePair(ref SurfaceNode proj, ref SurfaceNode tgt, double gap, double dist,
            double bounce, double friction, ref Vec3d outward, ref Vec3d impulseOutward)
        {
            double projInvMass = InverseMass(proj), tgtInvMass = InverseMass(tgt);
            double weight = projInvMass + tgtInvMass;
            Vec3d relVel = tgt.Velocity - proj.Velocity;
            Vec3d normal = new Vec3d(1, 0, 0);
            if (dist > 1e-12)
            {
                normal = (tgt.Pos - proj.Pos) * (1 / dist);
            }
            else if (relVel.SqrLength > 1e-24)
            {
                normal = relVel * (-1 / relVel.Length);
            }

            // split overlap correction by inv mass, fixed nodes stay put
            double depth = gap - dist;
            outward = outward - normal * depth;
            Vec3d correction = normal * (0.8 * depth / weight);
            proj.Pos = proj.Pos - correction * projInvMass;
            tgt.Pos = tgt.Pos + correction * tgtInvMass;

            double normalSpeed = Vec3d.Dot(relVel, normal);
            if (normalSpeed >= 0)
            {
                return 0;
            }

            double push = -(1 + bounce) * normalSpeed / weight;
            Vec3d impulse = normal * push;

            // friction goes against sliding along the contact
            Vec3d tangent = relVel - normal * normalSpeed;
            double tangentSpeed = tangent.Length;
            if (tangentSpeed > 1e-12)
            {
                impulse = impulse - tangent * (Math.Min(tangentSpeed / weight, push * friction) / tangentSpeed);
            }

            proj.Velocity = proj.Velocity - impulse * projInvMass;
            tgt.Velocity = tgt.Velocity + impulse * tgtInvMass;
            impulseOutward = impulseOutward - normal * push;
            return 1;
        }

        static double InverseMass(SurfaceNode node) => node.Anchored ? 0 : Math.Max(0, node.InverseMass);

        static bool Outside(Vec3d pos, Vec3d min, Vec3d max, double gap)
        {
            return pos.X < min.X - gap || pos.X > max.X + gap ||
                   pos.Y < min.Y - gap || pos.Y > max.Y + gap ||
                   pos.Z < min.Z - gap || pos.Z > max.Z + gap;
        }

        static void Include(Vec3d pos, ref Vec3d min, ref Vec3d max)
        {
            min = new Vec3d(Math.Min(min.X, pos.X), Math.Min(min.Y, pos.Y), Math.Min(min.Z, pos.Z));
            max = new Vec3d(Math.Max(max.X, pos.X), Math.Max(max.Y, pos.Y), Math.Max(max.Z, pos.Z));
        }
    }
}
