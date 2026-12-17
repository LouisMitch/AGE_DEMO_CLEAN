using System;
using System.Collections.Generic;
using System.Diagnostics;
using Ballistics.Core;

namespace Ballistic.MSS
{
    // advance nodes using spring and vol forces
    public class SurfaceMassSpringSolver
    {
        class BodyState
        {
            // cache refs to find out when the node and spring data needs rebuilding
            public SurfaceBody Body;
            public SurfaceEdge[] Edges;
            public SurfaceBendingConstraint[] Bends;

            // reused force and vol gradient arrays, one entry per node
            public Vec3d[] Forces, VolGrad;

            // number of springs pulling on each node, used to limit stiffness per substep
            public int[] LinkCount;
            public SurfaceMaterial Mat;
        }

        readonly List<BodyState> m_States = new List<BodyState>();
        readonly SurfaceBody[] m_SingleBody = new SurfaceBody[1];

        // smaller force steps help stiff springs stay stable
        public int Substeps = 8;
        public double SpringDampingRatio = 0.35;

        // accel is constant, vel damping also slows down free motion
        public Vec3d Acceleration;
        public double VelocityDampingRate;
        public bool EnableInterBodyCollision = true;
        public double CollisionThicknessFraction = 0.1; // extra contact dist as a fraction of spacing

        // stats used by the debug views
        public int LastSpringCount
        {
            get; private set;
        }
        public int LastBendSpringCount
        {
            get; private set;
        }
        public double LastMaximumAbsoluteStretch
        {
            get; private set;
        }
        public double LastCurrentVolume
        {
            get; private set;
        }
        public double LastSignedVolume
        {
            get; private set;
        }
        public double LastVolumeError
        {
            get; private set;
        }
        public bool LastVolumeForceApplied
        {
            get; private set;
        }
        public int LastPlasticStretchCount
        {
            get; private set;
        }
        public int LastPlasticBendCount
        {
            get; private set;
        }
        public int LastInterBodyVelocityImpulseCount
        {
            get; private set;
        }
        public bool LastStepHadInterBodyContact
        {
            get; private set;
        }
        public Vec3d LastStepContactOutward
        {
            get; private set;
        } // last push dir away from the tgt
        public long LastCollisionTicks
        {
            get; private set;
        } // contact time for the shot log

        internal double ContactThickness(IList<SurfaceBody> bodies)
        {
            double spacing = double.PositiveInfinity;
            foreach (SurfaceBody body in bodies)
            {
                if (body.SimSpacing > 0)
                {
                    spacing = Math.Min(spacing, body.SimSpacing);
                }
            }

            return double.IsPositiveInfinity(spacing) ? 0 : spacing * Math.Max(0, CollisionThicknessFraction);
        }

        // reuse the same step for a single body
        public void Step(SurfaceBody body, double dt)
        {
            m_SingleBody[0] = body ?? throw new ArgumentNullException(nameof(body));
            Step(m_SingleBody, dt);
        }

        // split the outer step into smaller force integration and contact passes
        public void Step(IList<SurfaceBody> bodies, double dt)
        {
            if (bodies == null || bodies.Count == 0)
            {
                throw new ArgumentException("need at least 1 body", nameof(bodies));
            }

            if (dt <= 0 || double.IsNaN(dt) || double.IsInfinity(dt))
            {
                throw new ArgumentOutOfRangeException(nameof(dt));
            }

            EnsureStates(bodies);
            ResetStepStatistics();
            LastStepHadInterBodyContact = false;
            LastStepContactOutward = default;
            LastCollisionTicks = 0;

            int substeps = Math.Max(1, Substeps);
            double h = dt / substeps; // sim time for one substep
            double damping = Math.Exp(-Math.Max(0, VelocityDampingRate) * h);

            double thickness = ContactThickness(bodies);
            bool sphereContacts = EnableInterBodyCollision && bodies.Count > 1;
            for (int i = 0; i < substeps; i++)
            {
                for (int b = 0; b < bodies.Count; b++)
                {
                    BodyState state = m_States[b];

                    // rebuild forces from the current pos and vel each substep
                    Array.Clear(state.Forces, 0, state.Forces.Length);
                    foreach (SurfaceEdge edge in state.Edges)
                    {
                        if (AddSpring(state, edge.A, edge.B, edge.RestLength, edge.StretchStiffness, h) && i == substeps - 1)
                        {
                            LastSpringCount++;
                        }
                    }

                    foreach (SurfaceBendingConstraint bend in state.Bends)
                    {
                        if (AddSpring(state, bend.OppositeA, bend.OppositeB, bend.RestOppositeDistance, bend.BendStiffness, h) && i == substeps - 1)
                        {
                            LastBendSpringCount++;
                        }
                    }

                    if (state.Body.HasRestVolume && AddVolumeForce(state, h))
                    {
                        LastVolumeForceApplied = true;
                    }

                    Integrate(state, h, damping);
                }

                if (sphereContacts)
                {
                    long collisionStart = Stopwatch.GetTimestamp();
                    foreach (BodyState state in m_States)
                    {
                        if (state.Body.Kind != SurfaceBodyKind.Projectile)
                        {
                            continue;
                        }

                        LastInterBodyVelocityImpulseCount += SurfaceSphereContacts.Resolve(state.Body, bodies,
                                                    SurfaceSphereContacts.NodeRadius(state.Body), thickness, state.Mat, out bool interBodyContact, out Vec3d outward);
                        LastStepHadInterBodyContact |= interBodyContact;
                        if (outward.SqrLength > 0)
                        {
                            LastStepContactOutward = outward;
                        }
                    }
                    LastCollisionTicks += Stopwatch.GetTimestamp() - collisionStart;
                }

                // update rest len after contact so the dent can stick
                for (int b = 0; b < bodies.Count; b++)
                {
                    ApplyPlasticity(bodies[b], h);
                }
            }

            foreach (SurfaceBody body in bodies)
            {
                foreach (SurfaceEdge edge in body.Edges)
                {
                    double len = (body.Nodes[edge.B].Pos - body.Nodes[edge.A].Pos).Length;
                    LastMaximumAbsoluteStretch = Math.Max(LastMaximumAbsoluteStretch, Math.Abs(len - edge.RestLength));
                }
                if (!body.HasRestVolume)
                {
                    continue;
                }

                double signedVol = CalculateSignedVolume(body);
                LastSignedVolume += signedVol;
                LastCurrentVolume += Math.Abs(signedVol);
                LastVolumeError += signedVol - body.RestSignedVolume;
            }
        }

        // reuse the buffers until the body or spring arrays change
        void EnsureStates(IList<SurfaceBody> bodies)
        {
            while (m_States.Count < bodies.Count)
            {
                m_States.Add(new BodyState());
            }

            for (int i = 0; i < bodies.Count; i++)
            {
                SurfaceBody body = bodies[i];
                if (body?.Nodes == null || body.Edges == null || body.BendingConstraints == null)
                {
                    throw new ArgumentException("body missing nodes, edges or bends", nameof(bodies));
                }

                BodyState state = m_States[i];
                state.Mat = body.Material.Valid();
                if (ReferenceEquals(state.Body, body) && ReferenceEquals(state.Edges, body.Edges) &&
                    ReferenceEquals(state.Bends, body.BendingConstraints) && state.Forces.Length == body.Nodes.Length)
                {
                    continue;
                }

                state.Body = body;
                state.Edges = body.Edges;
                state.Bends = body.BendingConstraints;
                state.Forces = new Vec3d[body.Nodes.Length];
                state.VolGrad = new Vec3d[body.Nodes.Length];
                state.LinkCount = new int[body.Nodes.Length];
                foreach (SurfaceEdge edge in state.Edges)
                {
                    state.LinkCount[edge.A]++;
                    state.LinkCount[edge.B]++;
                }
                foreach (SurfaceBendingConstraint bend in state.Bends)
                {
                    state.LinkCount[bend.OppositeA]++;
                    state.LinkCount[bend.OppositeB]++;
                }
            }
            if (m_States.Count > bodies.Count)
            {
                m_States.RemoveRange(bodies.Count, m_States.Count - bodies.Count);
            }
        }

        // Hooke force plus damping along the spring dir
        bool AddSpring(BodyState state, int ia, int ib, double restLen, double invStiffness, double h)
        {
            SurfaceNode a = state.Body.Nodes[ia], b = state.Body.Nodes[ib];
            double wa = InvMass(a), wb = InvMass(b);
            if (wa + wb <= 0 || restLen <= 0)
            {
                return false;
            }

            // nodes with more links need a lower stiffness cap per link
            double degreeMass = wa * state.LinkCount[ia] + wb * state.LinkCount[ib];
            Vec3d delta = b.Pos - a.Pos;
            double len = delta.Length;
            if (len <= 1e-12)
            {
                delta = b.RestPos - a.RestPos;
                if (delta.SqrLength <= 1e-24)
                {
                    return false;
                }
            }
            Vec3d dir = delta * (1 / delta.Length);
            double relSpeed = Vec3d.Dot(b.Velocity - a.Velocity, dir); // stretch or squash speed along the spring

            // limit k and damping for the current substep
            double k = Math.Min(1 / Math.Max(invStiffness, 1e-30), 0.5 / (degreeMass * h * h));
            double c = Math.Min(2 * Math.Max(0, SpringDampingRatio) * Math.Sqrt(k / (wa + wb)), 0.25 / (degreeMass * h));
            Vec3d force = dir * (k * (len - restLen) + c * relSpeed);
            state.Forces[ia] = state.Forces[ia] + force;
            state.Forces[ib] = state.Forces[ib] - force;
            return true;
        }

        // use the cap to measure vol and push nodes back toward rest vol
        bool AddVolumeForce(BodyState state, double h)
        {
            SurfaceBody body = state.Body;
            Vec3d[] grad = state.VolGrad;
            Array.Clear(grad, 0, grad.Length);
            double sixVol = 0;
            foreach (SurfaceFace face in body.Faces)
            {
                AccumulateVolumeTriangle(body, grad, face.A, face.B, face.C, ref sixVol);
            }

            int[] cap = body.VirtualBoundaryTriangles;
            for (int i = 0; i + 2 < cap.Length; i += 3)
            {
                AccumulateVolumeTriangle(body, grad, cap[i], cap[i + 1], cap[i + 2], ref sixVol);
            }

            double invMass = 0; // effective inv mass for the vol force
            double volRate = 0; // current rate of vol change from the node vel
            for (int i = 0; i < grad.Length; i++)
            {
                SurfaceNode node = body.Nodes[i];
                double w = InvMass(node);
                if (w <= 0)
                {
                    continue;
                }

                invMass += w * grad[i].SqrLength;
                volRate += Vec3d.Dot(grad[i], node.Velocity);
            }

            if (invMass <= 1e-30)
            {
                return false;
            }

            double k = Math.Min(1 / Math.Max(state.Mat.VolStiffness, 1e-30), 0.5 / (invMass * h * h));
            double c = Math.Min(2 * Math.Max(0, SpringDampingRatio) * Math.Sqrt(k / invMass), 0.25 / (invMass * h));

            // restore signed rest vol and damp how fast it is changing
            double pressure = -k * (sixVol / 6 - body.RestSignedVolume) - c * volRate;
            for (int i = 0; i < grad.Length; i++)
            {
                state.Forces[i] = state.Forces[i] + grad[i] * pressure;
            }

            return true;
        }

        // semi implicit Euler, update vel before moving the pos
        void Integrate(BodyState state, double h, double damping)
        {
            SurfaceNode[] nodes = state.Body.Nodes;
            for (int i = 0; i < nodes.Length; i++)
            {
                SurfaceNode node = nodes[i];
                node.PrevPos = node.Pos;
                double w = InvMass(node);
                if (w <= 0)
                {
                    node.Pos = node.RestPos;
                    node.Velocity = default;
                }
                else
                {
                    node.Velocity = (node.Velocity + (Acceleration + state.Forces[i] * w) * h) * damping;
                    node.Pos = node.Pos + node.Velocity * h;
                }
                nodes[i] = node;
            }
        }

        static double InvMass(SurfaceNode node) => node.Anchored ? 0 : Math.Max(0, node.InverseMass);

        // clear metrics before the next step
        void ResetStepStatistics()
        {
            LastSpringCount = 0;
            LastBendSpringCount = 0;
            LastMaximumAbsoluteStretch = 0;
            LastCurrentVolume = 0;
            LastSignedVolume = 0;
            LastVolumeError = 0;
            LastVolumeForceApplied = false;
            LastPlasticStretchCount = 0;
            LastPlasticBendCount = 0;
            LastInterBodyVelocityImpulseCount = 0;
        }

        // update rest vals if predicted strain passes yield
        void ApplyPlasticity(SurfaceBody body, double dt)
        {
            SurfaceMaterial material = body.Material.Valid();
            double yieldStrain = material.YieldStrain;
            double rate = material.RestLenChangeRate;
            if (rate <= 0)
            {
                return;
            }

            double fraction = 1.0 - Math.Exp(-rate * dt);
            if (fraction <= 0)
            {
                return;
            }

            for (int i = 0; i < body.Edges.Length; i++)
            {
                SurfaceEdge edge = body.Edges[i];
                SurfaceNode a = body.Nodes[edge.A], b = body.Nodes[edge.B];
                if ((a.Anchored || a.InverseMass <= 0) && (b.Anchored || b.InverseMass <= 0))
                {
                    continue;
                }

                if (UpdatePlasticRestLength(ref edge.RestLength, (b.Pos - a.Pos).Length, yieldStrain, fraction))
                {
                    body.Edges[i] = edge;
                    LastPlasticStretchCount++;
                }
            }
            for (int i = 0; i < body.BendingConstraints.Length; i++)
            {
                SurfaceBendingConstraint bend = body.BendingConstraints[i];
                SurfaceNode a = body.Nodes[bend.OppositeA], b = body.Nodes[bend.OppositeB];
                if ((a.Anchored || a.InverseMass <= 0) && (b.Anchored || b.InverseMass <= 0))
                {
                    continue;
                }

                if (UpdatePlasticRestLength(ref bend.RestOppositeDistance, (b.Pos - a.Pos).Length, yieldStrain, fraction))
                {
                    body.BendingConstraints[i] = bend;
                    LastPlasticBendCount++;
                }
            }
        }

        // move rest len toward current len by the part past yield
        static bool UpdatePlasticRestLength(ref double restLength, double currentLength, double yieldStrain, double fraction)
        {
            if (restLength <= 1e-12 || currentLength <= 1e-12)
            {
                return false;
            }

            double difference = currentLength - restLength;
            if (Math.Abs(difference) <= restLength * yieldStrain)
            {
                return false;
            }

            double change = (Math.Abs(difference) - restLength * yieldStrain) * fraction;
            if (change <= 1e-15)
            {
                return false;
            }

            restLength = Math.Max(1e-12, restLength + Math.Sign(difference) * change);
            return true;
        }

        // add tri vol and its gradients to movable nodes
        static void AccumulateVolumeTriangle(SurfaceBody body, Vec3d[] gradients, int ia, int ib, int ic, ref double sixVolume)
        {
            Vec3d a = VertexPosition(body, ia), b = VertexPosition(body, ib), c = VertexPosition(body, ic);
            sixVolume += Vec3d.Dot(a, Vec3d.Cross(b, c));
            if (ia < body.Nodes.Length)
            {
                gradients[ia] = gradients[ia] + Vec3d.Cross(b, c) * (1.0 / 6.0);
            }

            if (ib < body.Nodes.Length)
            {
                gradients[ib] = gradients[ib] + Vec3d.Cross(c, a) * (1.0 / 6.0);
            }

            if (ic < body.Nodes.Length)
            {
                gradients[ic] = gradients[ic] + Vec3d.Cross(a, b) * (1.0 / 6.0);
            }
        }

        // read a real node or fixed cap pt
        static Vec3d VertexPosition(SurfaceBody body, int index)
        {
            return index < body.Nodes.Length ? body.Nodes[index].Pos : body.VirtualBoundaryPos[index - body.Nodes.Length];
        }

        // sum signed vols from mesh and cap tris
        static double CalculateSignedVolume(SurfaceBody body)
        {
            double sixVolume = 0;
            for (int i = 0; i < body.Faces.Length; i++)
            {
                SurfaceFace face = body.Faces[i];
                sixVolume += Vec3d.Dot(body.Nodes[face.A].Pos,
                    Vec3d.Cross(body.Nodes[face.B].Pos, body.Nodes[face.C].Pos));
            }
            for (int i = 0; i + 2 < body.VirtualBoundaryTriangles.Length; i += 3)
            {
                Vec3d a = VertexPosition(body, body.VirtualBoundaryTriangles[i]);
                Vec3d b = VertexPosition(body, body.VirtualBoundaryTriangles[i + 1]);
                Vec3d c = VertexPosition(body, body.VirtualBoundaryTriangles[i + 2]);
                sixVolume += Vec3d.Dot(a, Vec3d.Cross(b, c));
            }
            return sixVolume / 6.0;
        }
    }
}
