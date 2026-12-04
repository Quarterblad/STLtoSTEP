using System;
using System.Collections.Generic;

namespace StlToStep
{
    internal enum SurfaceKind { Cylinder, Cone, Torus, Ellipse }

    internal sealed class FittedSurface
    {
        internal SurfaceKind Kind;
        internal Vec Center, Axis, Radial;
        internal double Radius;
        internal double Parameter; // Cone slope, torus minor radius or radial ellipse semiaxis.
        internal double AxialRadius;
        internal bool Outward;
        internal int Id;

        internal double Error(Vec p)
        {
            Vec d = p - Center;
            double z = d.Dot(Axis);
            double r = (d - Axis * z).Length;
            if (Kind == SurfaceKind.Ellipse)
            {
                double x = r - Radius;
                double normalized = Math.Sqrt(x * x / (Parameter * Parameter) + z * z / (AxialRadius * AxialRadius));
                if (normalized == 0) return Math.Min(Parameter, AxialRadius);
                return Math.Sqrt(x * x + z * z) * Math.Abs(1 - 1 / normalized);
            }
            if (Kind == SurfaceKind.Torus)
            {
                double offset = r - Radius;
                return Math.Abs(Math.Sqrt(offset * offset + z * z) - Parameter);
            }
            return Math.Abs(r - Radius - z * Parameter) / Math.Sqrt(1 + Parameter * Parameter);
        }

        internal Vec Normal(Vec p)
        {
            Vec d = p - Center;
            double z = d.Dot(Axis);
            Vec radial = d - Axis * z;
            if (Kind == SurfaceKind.Ellipse)
                return (radial.Unit() * ((radial.Length - Radius) / (Parameter * Parameter)) +
                    Axis * (z / (AxialRadius * AxialRadius))).Unit();
            if (Kind == SurfaceKind.Torus)
                return (radial.Unit() * (radial.Length - Radius) + Axis * z).Unit();
            return (radial.Unit() - Axis * Parameter).Unit();
        }

        internal double MeridianParameter(Vec point)
        {
            Vec d = point - Center;
            double z = d.Dot(Axis);
            if (Kind == SurfaceKind.Cylinder || Kind == SurfaceKind.Cone) return z;
            double x = d.Dot(Radial) - Radius;
            if (Kind == SurfaceKind.Torus) return Math.Atan2(z, x);
            return AxialRadius > Parameter ? Math.Atan2(-x / Parameter, z / AxialRadius) :
                Math.Atan2(z / AxialRadius, x / Parameter);
        }
    }

    internal sealed class FittedArc
    {
        internal Vec Center, Axis, Radial;
        internal double Radius;
    }

    internal struct FittedEdge
    {
        internal int A, B;
        internal FittedArc Arc;
        internal int[] Polyline;
        internal FittedSurface Seam;
    }

    internal sealed class FeatureGeometry
    {
        private readonly int firstPoint, firstEdge, slots;
        internal readonly List<Vec> Points = new List<Vec>();
        internal readonly List<FittedEdge> Edges = new List<FittedEdge>();
        internal readonly List<FittedSurface> Surfaces = new List<FittedSurface>();
        internal double TrimDeviation;

        internal FeatureGeometry(Mesh mesh, int cylinders)
        {
            firstPoint = checked(mesh.Points.Length + cylinders * 4);
            firstEdge = checked(cylinders * 6);
            slots = mesh.Vertices.Length;
        }

        internal int AddPoint(Vec point)
        {
            int id = checked(firstPoint + Points.Count);
            Points.Add(point);
            return id;
        }

        internal int AddEdge(int a, int b, FittedArc arc, int[] polyline = null, FittedSurface seam = null)
        {
            int id = checked(firstEdge + Edges.Count);
            Edges.Add(new FittedEdge { A = a, B = b, Arc = arc, Polyline = polyline, Seam = seam });
            return id;
        }

        internal int Use(int edge, bool forward) { return checked(slots + 2 * edge + (forward ? 0 : 1)); }

        internal int Reverse(int use) { return slots + ((use - slots) ^ 1); }
    }
}
