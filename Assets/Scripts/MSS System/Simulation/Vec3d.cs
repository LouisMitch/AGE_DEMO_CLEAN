using System;

namespace Ballistics.Core
{
    // sim vec with double precision
    public struct Vec3d
    {
        // 3 axis vals in double precision
        public double X, Y, Z;

        public Vec3d(double x, double y, double z)
        {
            X = x;
            Y = y;
            Z = z;
        }

        public static Vec3d operator +(Vec3d a, Vec3d b)
        {
            return new Vec3d(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        }
        public static Vec3d operator -(Vec3d a, Vec3d b)
        {
            return new Vec3d(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        }
        public static Vec3d operator *(Vec3d a, double s)
        {
            return new Vec3d(a.X * s, a.Y * s, a.Z * s);
        }

        // vec alignment and projection
        public static double Dot(Vec3d a, Vec3d b)
        {
            return a.X * b.X + a.Y * b.Y + a.Z * b.Z;
        }

        // perp vec used for tri normals and area
        public static Vec3d Cross(Vec3d a, Vec3d b)
        {
            return new Vec3d(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
        }

        // len squared for dist checks without a square root
        public double SqrLength
        {
            get
            {
                return X * X + Y * Y + Z * Z;
            }
        }
        public double Length
        {
            get
            {
                return Math.Sqrt(SqrLength);
            }
        }
    }
}
