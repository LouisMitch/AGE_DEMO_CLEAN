using System;
using Ballistics.Core;
#if UNITY_5_3_OR_NEWER
using UnityEngine;
using UnityEngine.Serialization;
#endif

namespace Ballistic.MSS
{
    public enum SurfaceBodyKind
    {
        Projectile, Target
    }
    public enum SurfaceNodeKind
    {
        Movable, Anchor
    }

    // mat vals for springs, vol and contact
    [Serializable]
    public struct SurfaceMaterial
    {
#if UNITY_5_3_OR_NEWER
        [Tooltip("Mass per unit of starting volume.")]
#endif
        public double Density;

        // stored as 1 / stiffness, lower vals resist change more
#if UNITY_5_3_OR_NEWER
        [Header("Stiffness")]
        [FormerlySerializedAs("StretchCompliance")]
        [FormerlySerializedAs("StretchInvStiffness")]
        [Tooltip("Lower values make edges harder to stretch.")]
#endif
        public double StretchStiffness;
#if UNITY_5_3_OR_NEWER
        [FormerlySerializedAs("BendCompliance")]
        [FormerlySerializedAs("BendInvStiffness")]
        [Tooltip("Lower values make the surface harder to bend.")]
#endif
        public double BendStiffness;
#if UNITY_5_3_OR_NEWER
        [FormerlySerializedAs("VolumeCompliance")]
        [FormerlySerializedAs("VolInvStiffness")]
        [Tooltip("Lower values increase resistance to volume changes.")]
#endif
        public double VolStiffness;

        // strain before rest len starts to change
#if UNITY_5_3_OR_NEWER
        [Header("Plasticity")]
        [FormerlySerializedAs("PlasticYield")]
        [Tooltip("Strain before permanent deformation starts. 0.05 means 5%.")]
#endif
        public double YieldStrain;

        // rest len change rate after yield, 0 turns it off
#if UNITY_5_3_OR_NEWER
        [FormerlySerializedAs("PlasticRate")]
        [Tooltip("Rate of permanent rest length change per simulated second. Zero disables it.")]
#endif
        public double RestLenChangeRate;

#if UNITY_5_3_OR_NEWER
        [Header("Contact")]
#endif
        public double Friction;

#if UNITY_5_3_OR_NEWER
        [HideInInspector]
#endif
        public double Restitution;

        public static SurfaceMaterial Default
        {
            get
            {
                // def vals
                return new SurfaceMaterial
                {
                    Density = 1,
                    StretchStiffness = 1e-6,
                    BendStiffness = 1e-4,
                    VolStiffness = 1e-8,
                    YieldStrain = 0.05,
                    RestLenChangeRate = 1000,
                    Friction = 0.4,
                    Restitution = 0
                };
            }
        }

        // fix bad vals and return the mat
        public SurfaceMaterial Valid()
        {
            SurfaceMaterial defaults = Default;
            if (!IsFinite(Density) || Density <= 0)
            {
                Density = defaults.Density;
            }

            if (!IsFinite(StretchStiffness) || StretchStiffness < 0)
            {
                StretchStiffness = defaults.StretchStiffness;
            }

            if (!IsFinite(BendStiffness) || BendStiffness < 0)
            {
                BendStiffness = defaults.BendStiffness;
            }

            if (!IsFinite(VolStiffness) || VolStiffness < 0)
            {
                VolStiffness = defaults.VolStiffness;
            }

            if (!IsFinite(YieldStrain) || YieldStrain < 0)
            {
                YieldStrain = defaults.YieldStrain;
            }

            if (!IsFinite(RestLenChangeRate) || RestLenChangeRate < 0)
            {
                RestLenChangeRate = defaults.RestLenChangeRate;
            }

            if (!IsFinite(Friction))
            {
                Friction = defaults.Friction;
            }

            if (!IsFinite(Restitution))
            {
                Restitution = defaults.Restitution;
            }

            Friction = Math.Max(0, Friction);
            Restitution = Math.Max(0, Math.Min(1, Restitution));
            return this;
        }


        // check for NaN or inf
        static bool IsFinite(double value)
        {
            return !double.IsNaN(value) && !double.IsInfinity(value);
        }
    }


    /// <summary>one mesh node</summary>
    public struct SurfaceNode
    {
        // current pos, prev step pos and rest pos
        public Vec3d Pos;
        public Vec3d PrevPos;
        public Vec3d RestPos;
        public Vec3d Velocity;

        // node share of the bodys total mass
        public double Mass;

        // inv mass 0 means the node is fixed
        public double InverseMass;

        // dist along the mesh, used to mark the hit core
        public double DistanceFromImpact;
        public bool InAffectedRegion;
        public SurfaceNodeKind Kind;
        public bool Anchored
        {
            get
            {
                return Kind == SurfaceNodeKind.Anchor;
            }
        }
    }

    /// <summary>one mesh edge</summary>
    public struct SurfaceEdge
    {
        public int A, B;

        // len the edge wants to return to, can change after yield
        public double RestLength;
        public double StretchStiffness;

        // face ids used for connected tri checks
        public int AdjacentFace0, AdjacentFace1;
        public int AdjacentFaceCount;
    }

    /// <summary>one mesh tri</summary>
    public struct SurfaceFace
    {
        public int A, B, C;
        public int AdjacentFaceAB, AdjacentFaceBC, AdjacentFaceCA;
        public double RestArea;
    }

    /// <summary>bend constraint for tris on a shared edge</summary>
    public struct SurfaceBendingConstraint
    {
        public int EdgeA, EdgeB;

        // verts across the hinge, used for bend dist
        public int OppositeA, OppositeB;
        public int FaceA, FaceB;
        public double RestOppositeDistance;
        public double BendStiffness;
    }


    public class SurfaceBody
    {
        // proj or tgt?
        public SurfaceBodyKind Kind;

        // mesh nodes, edges, tris and bend constraints
        public SurfaceNode[] Nodes = new SurfaceNode[0];
        public SurfaceEdge[] Edges = new SurfaceEdge[0];
        public SurfaceFace[] Faces = new SurfaceFace[0];
        public SurfaceBendingConstraint[] BendingConstraints = new SurfaceBendingConstraint[0];

        // node ids on the patch rim
        public int[] PerimeterNodeIndices = new int[0];

        // extra pts that close the patch for the vol calc
        public Vec3d[] VirtualBoundaryPos = new Vec3d[0];

        // ids below Nodes.Length use Nodes, else use VirtualBoundaryPos[id - Nodes.Length]
        public int[] VirtualBoundaryTriangles = new int[0];

        // core radius and outer guard width in sim units
        public double AffectedRegionRadius;
        public double GuardBandWidth;

        // node spacing in sim units
        public double SimSpacing;

        public SurfaceMaterial Material = SurfaceMaterial.Default;


        // body vol at the start of the sim
        public double RestVolume;
        public double TotalMass;

        // same vol with the sign from tri winding
        public double RestSignedVolume;

        // inward dir at the tgt hit
        public Vec3d ImpactDir;

        // run the vol constraint only after init
        public bool HasRestVolume;

        // debug flag for the fallback cap
        public bool UsesInteriorCap;
    }

    // debug info for mesh top
    public class SurfaceTopRep
    {
        public int BoundaryEdgeCount;
        public int NonManifoldEdgeCount;
        public int InconsistentWindingEdgeCount;
        public int ReorientedFaceCount;
        public int DegenerateFaceCount;
        public int ConnectedComponentCount;
        public bool TargetRimFailed;
        public bool IsClosed;
        public bool IsValid;
        public readonly System.Collections.Generic.List<string> Errors = new System.Collections.Generic.List<string>();
        public readonly System.Collections.Generic.List<string> Warnings = new System.Collections.Generic.List<string>();

        // pack mesh top stats into the debug log
        public override string ToString()
        {
            return "valid=" + IsValid + ", closed=" + IsClosed + ", faceGroups=" + ConnectedComponentCount +
                   ", rimEdges=" + BoundaryEdgeCount + ", nonManifoldEdges=" + NonManifoldEdgeCount +
                   ", badWindingEdges=" + InconsistentWindingEdgeCount + ", flippedFaces=" + ReorientedFaceCount +
                   ", degenerateFaces=" + DegenerateFaceCount;
        }
    }

    public class SurfaceGenerationResult
    {
        public SurfaceBody Body;
        public SurfaceTopRep TopRep = new SurfaceTopRep();
        public int WeldedInputVertCount;
        public int SubRounds;

        // src vert to sim node map, -1 means outside the patch
        public int[] SourceVertToNode;
        public string Error;
        public bool IsValid
        {
            get
            {
                return Body != null && TopRep != null && TopRep.IsValid && string.IsNullOrEmpty(Error);
            }
        }
    }
}
