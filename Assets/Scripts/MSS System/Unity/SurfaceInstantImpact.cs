using System;
using System.Threading;
using System.Threading.Tasks;
using Ballistics.Core;
using UnityEngine;
using UnityEngine.Serialization;
using Stopwatch = System.Diagnostics.Stopwatch;
using static Ballistic.MSS.SurfaceImpactBodies;

namespace Ballistic.MSS
{
    // run instant or slow shots and return the finished mesh
    public static class SurfaceInstantImpact
    {
        // cached proj build for reuse between shots
        public class PreparedProjectile
        {
            internal readonly SurfaceMeshBuild Template;
            internal readonly Vector3 Forward;

            internal PreparedProjectile(SurfaceMeshBuild template, Vector3 forward)
            {
                Template = template;
                Forward = forward;
            }
        }

        [Serializable]
        public struct Settings
        {
            [Header("Target Patch")]
            public float TargetRadius;
            [Tooltip("Extra width around the patch up to the anchored edge.")]
            public float GuardBand;
            [HideInInspector] public float Spacing;

            [Header("Mesh Generation")]
            [Tooltip("World size of one lattice spacing.")]
            public float UnityUnitsPerSimUnit;
            public int MaximumFaces;

            [Header("Projectile")]
            public float StartingClearance;
            [Tooltip("Impact speed in simulation units per simulated second.")]
            public float SimulationEntrySpeed;

            [Header("Solver")]
            public float Timestep;
            public int Steps;
            [FormerlySerializedAs("SolverIterations")]
            public int Substeps;
            [Min(0f)] public float SpringDampingRatio;
            public float VelocityDampingRate;
            [Tooltip("Target contact margin as a fraction of the smaller lattice spacing.")]
            public float CollisionThicknessFraction;
            [Tooltip("Simulation units per simulated second squared.")]
            public Vector3 Acceleration;


            // default shot settings
            public static Settings Default => new Settings
            {
                TargetRadius = 0.2f,
                GuardBand = 0.1f,
                Spacing = 1f,
                UnityUnitsPerSimUnit = 1f,
                StartingClearance = 0.2f,
                SimulationEntrySpeed = 5f,
                Timestep = 0.0001f,
                Steps = 100,
                Substeps = 8,
                SpringDampingRatio = 0.35f,
                MaximumFaces = 12000,
                VelocityDampingRate = 10f,
                CollisionThicknessFraction = 0.1f
            };
        }

        public class Result
        {
            internal ColliderFrame Colliders { get; set; }

            internal MeshFilter Target;
            internal Mesh SourceMesh;
            public Mesh DeformedMesh
            {
                get; internal set;
            }
            public string Error
            {
                get; internal set;
            }
            public bool HasRebound
            {
                get; internal set;
            }
            public Vector3 ReboundPosition
            {
                get; internal set;
            }
            public Vector3 ReboundVelocity
            {
                get; internal set;
            }
            public int Steps
            {
                get; internal set;
            }
            public float TargetRadiusUsed
            {
                get; internal set;
            }
            public double PreparationMilliseconds
            {
                get; internal set;
            }
            public double SolverMilliseconds
            {
                get; internal set;
            }

            // collision time is part of solve time, contact steps count once per step
            public double CollisionMilliseconds
            {
                get; internal set;
            }
            public int ContactSteps
            {
                get; internal set;
            }
            public double MeshBuildMilliseconds
            {
                get; internal set;
            }
            public double TotalMilliseconds
            {
                get; internal set;
            }

            /// <summary>Call on Unity's main thread. The caller owns the generated mesh and its lifetime.</summary>
            public bool TryApply()
            {
                if (Target == null || DeformedMesh == null || Target.sharedMesh != SourceMesh)
                {
                    return false;
                }

                Target.sharedMesh = DeformedMesh;
                return true;
            }
        }

        /// <summary>Call once on Unity's main thread. The returned snapshot can be reused for later impacts.</summary>
        public static PreparedProjectile PrepareProjectile(MeshFilter source, SurfaceMaterial material,
            float spacing = 1f, float unityUnitsPerSimUnit = 1f, int maximumFaces = 12000)
        {
            if (source == null)
            {
                throw new ArgumentNullException(nameof(source));
            }

            if (!Positive(spacing) || !Positive(unityUnitsPerSimUnit) || maximumFaces < 1)
            {
                throw new ArgumentException("proj spacing, scale and maxFaces need to be above 0");
            }

            SurfaceMeshBuild template = SurfaceMeshAdapter.GenerateProjectile(source, spacing, unityUnitsPerSimUnit, material, maximumFaces);
            if (!template.IsValid)
            {
                throw new ArgumentException(DescribeFailure(template), nameof(source));
            }

            return new PreparedProjectile(template, source.transform.forward);
        }

        /// <summary>Optional conversion from a collider pick to the current rendered surface. Call on the main thread.</summary>
        public static Vector3 ResolveSurfaceHit(MeshFilter target, Ray ray, float maximumDistance, Vector3 colliderHit)
        {
            if (target == null || target.sharedMesh == null || !target.sharedMesh.isReadable)
            {
                return colliderHit;
            }

            return SurfaceMeshAdapter.FindSurfaceHit(target.sharedMesh, target.transform, ray, maximumDistance, colliderHit);
        }

        /// <summary>The Unity velocity is used to scale an outgoing rebound. Simulation speed comes from Settings.</summary>
        public static Task<Result> SimulateAsync(PreparedProjectile projectile, MeshFilter target,
            Vector3 hitPoint, Vector3 shotDirection, Vector3 unityEntryVelocity, SurfaceMaterial targetMaterial,
            Settings settings, CancellationToken cancellationToken = default)
        {
            return SimulateAsync(projectile, target, hitPoint, shotDirection, unityEntryVelocity.magnitude,
                targetMaterial, settings, cancellationToken);
        }

        /// <summary>
        /// Call on Unity's main thread. The fixed solver batch runs on a worker.
        /// A successful result owns a new mesh. Call TryApply or destroy the generated mesh on the main thread.
        /// </summary>
        public static Task<Result> SimulateAsync(PreparedProjectile projectile, MeshFilter target,
            Vector3 hitPoint, Vector3 shotDirection, float unityEntrySpeed, SurfaceMaterial targetMaterial,
            Settings settings, CancellationToken cancellationToken = default)
        {
            return Simulate(projectile, target, hitPoint, shotDirection, unityEntrySpeed, targetMaterial,
                settings, 0, null, cancellationToken);
        }

        public class VisualFrame
        {
            internal ColliderFrame Colliders { get; set; }

            // rebound pos and vel in Unity units for the slow path line
            public bool HasRebound
            {
                get; internal set;
            }
            public Vector3 ReboundPosition
            {
                get; internal set;
            }
            public Vector3 ReboundVelocity
            {
                get; internal set;
            }
            public Vector3[] ProjectileNodes
            {
                get; internal set;
            }
            public Vector3[] TargetNodes
            {
                get; internal set;
            }
            public int[] ProjectileEdges
            {
                get; internal set;
            }
            public int[] ProjectileTriangles
            {
                get; internal set;
            }
            public int[] TargetEdges
            {
                get; internal set;
            }
        }

        internal sealed class ColliderFrame
        {
            internal Vector3[] ProjectileNodes;
            internal float ProjectileRadius;
            internal float TargetMargin;
            internal Vector3[] TargetNodes;
        }

        /// <summary>Updates a temporary target mesh between batches. Apply the returned result to keep the final shape.</summary>
        public static Task<Result> SimulateVisualAsync(PreparedProjectile projectile, MeshFilter target,
            Vector3 hitPoint, Vector3 shotDirection, Vector3 unityEntryVelocity, SurfaceMaterial targetMaterial,
            Settings settings, int stepsPerFrame, Action<VisualFrame> onFrame = null,
            CancellationToken cancellationToken = default)
        {
            if (stepsPerFrame < 1)
            {
                throw new ArgumentOutOfRangeException(nameof(stepsPerFrame));
            }

            return Simulate(projectile, target, hitPoint, shotDirection, unityEntryVelocity.magnitude,
                            targetMaterial, settings, stepsPerFrame, onFrame, cancellationToken);
        }

        internal static async Task<Result> Simulate(PreparedProjectile projectile, MeshFilter target,
            Vector3 hitPoint, Vector3 shotDirection, float unityEntrySpeed, SurfaceMaterial targetMaterial,
            Settings settings, int stepsPerFrame, Action<VisualFrame> onFrame, CancellationToken cancellationToken,
            bool captureColliders = false)
        {
            if (SynchronizationContext.Current == null)
            {
                throw new InvalidOperationException("start impact on Unity main thread with sync context");
            }

            if (projectile == null)
            {
                throw new ArgumentNullException(nameof(projectile));
            }

            if (target == null)
            {
                throw new ArgumentNullException(nameof(target));
            }

            Validate(settings, unityEntrySpeed, shotDirection);
            cancellationToken.ThrowIfCancellationRequested();

            Stopwatch total = Stopwatch.StartNew();
            Mesh source = target.sharedMesh;
            Result result = new Result { Target = target, SourceMesh = source, TargetRadiusUsed = settings.TargetRadius };
            if (source == null || !source.isReadable)
            {
                result.Error = "tgt mesh needs Read/Write";
                return result;
            }

            Transform targetTransform = target.transform;
            Matrix4x4 worldToLocal = targetTransform.worldToLocalMatrix;
            shotDirection.Normalize();
            float scale = settings.UnityUnitsPerSimUnit;
            if (!SurfaceTargetRefinement.TryRefine(source, targetTransform, hitPoint,
                (settings.TargetRadius + settings.GuardBand + settings.Spacing) * scale,
                settings.Spacing * scale, settings.MaximumFaces, out Mesh workingMesh, out string refinementError))
            {
                result.Error = refinementError;
                return result;
            }

            Mesh preview = null;
            try
            {
                float radius = settings.TargetRadius;
                float guardBand = settings.GuardBand;
                SurfaceMeshBuild patch = BuildPatch(radius, guardBand);
                for (int retry = 0; retry < 3 && patch.CanRetryTargetPatch; retry++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    radius *= 0.75f;
                    guardBand *= 0.75f;
                    SurfaceMeshBuild candidate = BuildPatch(radius, guardBand);
                    if (!candidate.IsValid || !Array.Exists(candidate.Generation.Body.Nodes, node => node.InverseMass > 0))
                    {
                        continue;
                    }

                    patch = candidate;
                    result.TargetRadiusUsed = radius;
                }
                if (!patch.IsValid)
                {
                    result.Error = DescribeFailure(patch) +
                        (patch.CanRetryTargetPatch ? " smaller patches failed too" : "");
                    return result;
                }

                SurfaceEnvironment environment = CreateEnvironment(projectile, patch, shotDirection, settings);
                result.PreparationMilliseconds = total.Elapsed.TotalMilliseconds;
                Vec3d surfaceOutward = patch.Generation.Body.ImpactDir * -1; // fallback if contacts give no dir
                float reboundSpeedScale = unityEntrySpeed / settings.SimulationEntrySpeed; // sim exit vel to Unity vel
                BatchResult batch = default;
                float colliderRadius = captureColliders
                    ? (float)(SurfaceSphereContacts.NodeRadius(environment.Bodies[0]) * scale) : 0;
                float contactMargin = captureColliders
                    ? (float)(environment.Solver.ContactThickness(environment.Bodies) * scale) : 0;
                if (stepsPerFrame == 0)
                {
                    batch = await Task.Run(
                        () => RunBatch(environment, settings.Steps, settings.Timestep, surfaceOutward,
                            cancellationToken, captureFirstContact: captureColliders ? SaveColliderFrame : null),
                        cancellationToken);
                    if (captureColliders && result.Colliders == null)
                    {
                        SaveColliderFrame();
                    }
                }
                else
                {
                    await PlaySlow();
                    if (result.Error != null)
                    {
                        return result;
                    }
                }
                cancellationToken.ThrowIfCancellationRequested();

                result.Steps = settings.Steps;
                result.SolverMilliseconds = batch.Milliseconds;
                result.CollisionMilliseconds = batch.CollisionTicks * (1000.0 / Stopwatch.Frequency);
                result.ContactSteps = batch.ContactSteps;
                if (target == null || target.sharedMesh != (preview != null ? preview : source))
                {
                    result.Error = "tgt mesh changed during sim";
                    return result;
                }
                if (batch.HasRebound)
                {
                    result.HasRebound = true;
                    result.ReboundPosition = patch.OriginWorld + ToVector(batch.Position) * scale;
                    result.ReboundVelocity = ToVector(batch.Velocity) * reboundSpeedScale;
                }
                Stopwatch meshTimer = Stopwatch.StartNew();
                result.DeformedMesh = BuildDeformedMesh(workingMesh, patch, worldToLocal, out string error);
                result.Error = error;
                result.MeshBuildMilliseconds = meshTimer.Elapsed.TotalMilliseconds;
                return result;

                // save one collider frame for an instant shot
                void SaveColliderFrame()
                {
                    result.Colliders = new ColliderFrame
                    {
                        ProjectileNodes = CapturePositions(environment.Bodies[0], patch.OriginWorld, scale),
                        TargetNodes = CapturePositions(environment.Bodies[1], patch.OriginWorld, scale),
                        ProjectileRadius = colliderRadius,
                        TargetMargin = contactMargin
                    };
                }

                // solve a batch per frame and show the current mesh
                async Task PlaySlow()
                {
                    preview = UnityEngine.Object.Instantiate(workingMesh);
                    preview.MarkDynamic();
                    target.sharedMesh = preview;
                    int[] projectileEdges = onFrame == null ? null : CaptureEdges(environment.Bodies[0]);
                    int[] projectileTriangles = onFrame == null ? null : CaptureTriangles(environment.Bodies[0]);
                    int[] targetEdges = onFrame == null ? null : CaptureEdges(environment.Bodies[1]);
                    PublishFrame();
                    int completed = 0;
                    while (completed < settings.Steps)
                    {
                        await Awaitable.NextFrameAsync(cancellationToken);
                        int count = Math.Min(stepsPerFrame, settings.Steps - completed);
                        BatchResult previous = batch;
                        batch = await Task.Run(
                            () => RunBatch(environment, count, settings.Timestep, surfaceOutward, cancellationToken, previous),
                            cancellationToken);
                        cancellationToken.ThrowIfCancellationRequested();
                        if (target == null || target.sharedMesh != preview)
                        {
                            result.Error = "tgt mesh changed during playback";
                            return;
                        }
                        completed += count;
                        Vector3[] positions = BuildDeformedPositions(workingMesh, patch, worldToLocal, out _);
                        if (positions != null)
                        {
                            WriteVertices(preview, positions);
                        }

                        PublishFrame();
                    }

                    void PublishFrame()
                    {
                        if (onFrame == null)
                        {
                            return;
                        }

                        VisualFrame frame = new VisualFrame
                        {
                            ProjectileNodes = CapturePositions(environment.Bodies[0], patch.OriginWorld, scale),
                            TargetNodes = CapturePositions(environment.Bodies[1], patch.OriginWorld, scale),
                            ProjectileEdges = projectileEdges,
                            ProjectileTriangles = projectileTriangles,
                            TargetEdges = targetEdges,
                            HasRebound = batch.HasRebound,
                            ReboundPosition = batch.HasRebound ? patch.OriginWorld + ToVector(batch.Position) * scale : default,
                            ReboundVelocity = batch.HasRebound ? ToVector(batch.Velocity) * reboundSpeedScale : default
                        };
                        if (captureColliders)
                        {
                            frame.Colliders = new ColliderFrame
                            {
                                ProjectileNodes = frame.ProjectileNodes,
                                TargetNodes = frame.TargetNodes,
                                ProjectileRadius = colliderRadius,
                                TargetMargin = contactMargin
                            };
                        }

                        onFrame(frame);
                    }
                }

                SurfaceMeshBuild BuildPatch(float patchRadius, float patchGuardBand)
                {
                    return SurfaceMeshAdapter.GenerateTargetPatch(workingMesh, targetTransform, hitPoint, patchRadius,
                        settings.Spacing, scale, targetMaterial, patchGuardBand, settings.MaximumFaces, true, ToVec(shotDirection));
                }
            }
            finally
            {
                if (preview != null && target != null && target.sharedMesh == preview)
                {
                    target.sharedMesh = source;
                }

                if (preview != null)
                {
                    UnityEngine.Object.Destroy(preview);
                }
                if (workingMesh != source)
                {
                    UnityEngine.Object.Destroy(workingMesh);
                }

                result.TotalMilliseconds = total.Elapsed.TotalMilliseconds;
            }
        }

        static SurfaceEnvironment CreateEnvironment(PreparedProjectile prepared, SurfaceMeshBuild patch,
            Vector3 direction, Settings settings)
        {
            SurfaceBody target = patch.Generation.Body;
            SurfaceMeshBuild template = prepared.Template;
            SurfaceBody projectile = CloneBody(template.Generation.Body);
            Vector3 inward = ToVector(target.ImpactDir).normalized;
            float approach = Vector3.Dot(direction, inward);
            if (approach <= 0f)
            {
                throw new InvalidOperationException("shot dir needs to point into tgt");
            }

            Quaternion alignment = Quaternion.FromToRotation(prepared.Forward, direction);
            float scale = settings.UnityUnitsPerSimUnit;
            float sphereRadius = (float)(SurfaceSphereContacts.NodeRadius(projectile) * template.UnityUnitsPerSimUnit);
            float worldSpacing = (float)Math.Min(projectile.SimSpacing * template.UnityUnitsPerSimUnit, target.SimSpacing * scale);
            float gap = sphereRadius + settings.CollisionThicknessFraction * worldSpacing;

            // start with every proj sphere clear of the tgt plane
            float clearance = float.NegativeInfinity;
            for (int i = 0; i < projectile.Nodes.Length; i++)
            {
                Vector3 offset = alignment * (ToVector(projectile.Nodes[i].Pos) * template.UnityUnitsPerSimUnit);
                float planeClearance = (Vector3.Dot(offset, inward) + gap) / approach;
                clearance = Mathf.Max(clearance, Mathf.Max(Vector3.Dot(offset, direction), planeClearance));
            }
            Vector3 start = patch.OriginWorld - direction * (clearance + settings.StartingClearance * scale);
            PlaceProjectile(projectile, template, patch.OriginWorld, scale, alignment, start - template.OriginWorld);
            Vec3d velocity = ToVec(direction) * settings.SimulationEntrySpeed;
            for (int i = 0; i < projectile.Nodes.Length; i++)
            {
                SurfaceNode node = projectile.Nodes[i];
                if (!node.Anchored && node.InverseMass > 0)
                {
                    node.Velocity = velocity;
                }

                projectile.Nodes[i] = node;
            }

            SurfaceMassSpringSolver solver = new SurfaceMassSpringSolver
            {
                Substeps = settings.Substeps,
                SpringDampingRatio = settings.SpringDampingRatio,
                VelocityDampingRate = settings.VelocityDampingRate,
                CollisionThicknessFraction = settings.CollisionThicknessFraction,
                Acceleration = ToVec(settings.Acceleration)
            };
            SurfaceEnvironment environment = new SurfaceEnvironment(solver);
            environment.AddBody(projectile);
            environment.AddBody(target);
            return environment;
        }

        struct BatchResult
        {
            internal double Milliseconds;

            // keep raw ticks across substeps and playback batches, convert at the end
            internal long CollisionTicks;
            internal int ContactSteps;
            internal bool HadContact;
            internal bool HasRebound;

            // save exit pos and vel, plus the last contact dir between slow batches
            internal Vec3d Position, Velocity, ContactOutward;
        }

        static BatchResult RunBatch(SurfaceEnvironment environment, int steps, double timestep,
            Vec3d surfaceOutward, CancellationToken cancellationToken, BatchResult result = default,
            Action captureFirstContact = null)
        {
            Stopwatch timer = Stopwatch.StartNew();
            for (int step = 0; step < steps; step++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                environment.Step(timestep);
                result.CollisionTicks += environment.Solver.LastCollisionTicks;
                bool inContact = environment.Solver.LastStepHadInterBodyContact;
                if (inContact)
                {
                    if (!result.HadContact)
                    {
                        captureFirstContact?.Invoke();
                    }

                    result.ContactSteps++;
                    result.HadContact = true;
                    result.HasRebound = false; // new contact replaces the old exit path
                    Vec3d outward = environment.Solver.LastStepContactOutward;
                    double outwardLen = outward.Length;
                    result.ContactOutward = outwardLen > 1e-12 ? outward * (1 / outwardLen) : surfaceOutward;
                }
                else if (result.HadContact && !result.HasRebound)
                {
                    Vec3d position = default, velocity = default;
                    double mass = 0;
                    foreach (SurfaceNode node in environment.Bodies[0].Nodes)
                    {
                        if (node.InverseMass <= 0)
                        {
                            continue;
                        }

                        position = position + node.Pos * node.Mass;
                        velocity = velocity + node.Velocity * node.Mass;
                        mass += node.Mass;
                    }

                    // a grazing bounce can still travel forward while leaving the surface
                    if (mass > 0 && Vec3d.Dot(velocity, result.ContactOutward) > mass * 1e-9)
                    {
                        result.Position = position * (1 / mass);
                        result.Velocity = velocity * (1 / mass);
                        result.HasRebound = true;
                    }
                }
            }
            result.Milliseconds += timer.Elapsed.TotalMilliseconds;
            return result;
        }

        static int[] CaptureEdges(SurfaceBody body)
        {
            int[] indices = new int[body.Edges.Length * 2];
            for (int i = 0; i < body.Edges.Length; i++)
            {
                indices[i * 2] = body.Edges[i].A;
                indices[i * 2 + 1] = body.Edges[i].B;
            }
            return indices;
        }

        static int[] CaptureTriangles(SurfaceBody body)
        {
            int[] indices = new int[body.Faces.Length * 3];
            bool reverseWinding = body.RestSignedVolume < 0;
            for (int i = 0; i < body.Faces.Length; i++)
            {
                indices[i * 3] = body.Faces[i].A;
                indices[i * 3 + 1] = reverseWinding ? body.Faces[i].C : body.Faces[i].B;
                indices[i * 3 + 2] = reverseWinding ? body.Faces[i].B : body.Faces[i].C;
            }
            return indices;
        }

        static Vector3[] CapturePositions(SurfaceBody body, Vector3 origin, float scale)
        {
            Vector3[] positions = new Vector3[body.Nodes.Length];
            for (int i = 0; i < positions.Length; i++)
            {
                positions[i] = origin + ToVector(body.Nodes[i].Pos) * scale;
            }

            return positions;
        }

        static Mesh BuildDeformedMesh(Mesh workingMesh, SurfaceMeshBuild patch, Matrix4x4 worldToLocal, out string error)
        {
            Vector3[] positions = BuildDeformedPositions(workingMesh, patch, worldToLocal, out error);
            if (positions == null)
            {
                return null;
            }

            Mesh mesh = UnityEngine.Object.Instantiate(workingMesh);
            mesh.name = workingMesh.name.EndsWith(" (MSS)") ? workingMesh.name : workingMesh.name + " (MSS)";
            WriteVertices(mesh, positions);
            return mesh;
        }

        static Vector3[] BuildDeformedPositions(Mesh workingMesh, SurfaceMeshBuild patch, Matrix4x4 worldToLocal, out string error)
        {
            Vector3[] positions = workingMesh.vertices;
            int[] nodeMap = patch.Generation.SourceVertToNode;
            SurfaceNode[] nodes = patch.Generation.Body.Nodes;
            bool changed = false;
            for (int i = 0; i < positions.Length; i++)
            {
                int node = nodeMap[i];
                if (node < 0 || nodes[node].Anchored)
                {
                    continue;
                }

                Vector3 world = ToVector(nodes[node].Pos - nodes[node].RestPos) * patch.UnityUnitsPerSimUnit;
                Vector3 local = worldToLocal.MultiplyVector(world);
                if (!NonNegative(local.sqrMagnitude))
                {
                    error = "sim returned a bad vert offset";
                    return null;
                }
                positions[i] += local;
                changed |= local.sqrMagnitude > 0f;
            }
            if (!changed)
            {
                error = "no tgt dent in the steps run";
                return null;
            }

            error = null;
            return positions;
        }

        static void WriteVertices(Mesh mesh, Vector3[] positions)
        {
            mesh.vertices = positions;
            mesh.RecalculateNormals();
            if (mesh.HasVertexAttribute(UnityEngine.Rendering.VertexAttribute.Tangent) &&
                mesh.HasVertexAttribute(UnityEngine.Rendering.VertexAttribute.TexCoord0))
            {
                mesh.RecalculateTangents();
            }

            mesh.RecalculateBounds();
        }

        static string DescribeFailure(SurfaceMeshBuild build)
        {
            SurfaceGenerationResult generation = build.Generation;
            return generation.Error ?? (generation.TopRep.Errors.Count > 0
                ? string.Join(" ", generation.TopRep.Errors) : "mesh gen failed");
        }

        static void Validate(Settings settings, float entrySpeed, Vector3 direction)
        {
            if (!Positive(settings.Spacing) || !Positive(settings.TargetRadius) || !NonNegative(settings.GuardBand) ||
                !Positive(settings.UnityUnitsPerSimUnit) || !NonNegative(settings.StartingClearance) ||
                !Positive(settings.SimulationEntrySpeed) || !Positive(settings.Timestep) ||
                !NonNegative(settings.VelocityDampingRate) || !NonNegative(settings.CollisionThicknessFraction) ||
                !NonNegative(settings.Acceleration.sqrMagnitude) || settings.Steps < 1 || settings.Substeps < 1 ||
                !NonNegative(settings.SpringDampingRatio) ||
                settings.MaximumFaces < 1)
            {
                throw new ArgumentException("bad impact settings", nameof(settings));
            }

            if (!NonNegative(entrySpeed))
            {
                throw new ArgumentOutOfRangeException(nameof(entrySpeed));
            }

            if (!Positive(direction.sqrMagnitude) || direction.sqrMagnitude < 1e-12f)
            {
                throw new ArgumentException("need a shot dir above zero len", nameof(direction));
            }
        }

        static bool Positive(float value) => value > 0 && !float.IsInfinity(value);
        static bool NonNegative(float value) => value >= 0 && !float.IsInfinity(value);
        static Vec3d ToVec(Vector3 value) => new Vec3d(value.x, value.y, value.z);
        static Vector3 ToVector(Vec3d value) => new Vector3((float)value.X, (float)value.Y, (float)value.Z);
    }
}
