using System;
using System.Collections.Generic;
using System.Threading;

namespace StlToStep
{
    internal sealed class TrimmedCylinderFitter
    {
        private struct Circle
        {
            internal Vec Center;
            internal double Radius;
        }

        private struct TrimmedFace
        {
            internal int Seed;
            internal List<int[]> Loops;
        }

        private readonly Mesh mesh;
        private readonly List<Face>[] shells;
        private readonly int[] patch, faceSize, visited;
        private readonly bool[] covered, activeBoundary;
        private readonly FeatureGeometry geometry;
        private readonly double tolerance, precision;
        private readonly CancellationToken token;
        private readonly Vec[] projected;
        private readonly bool[] eligible;
        private readonly List<int> group = new List<int>();
        private readonly HashSet<int> points = new HashSet<int>();
        private readonly HashSet<int> removed = new HashSet<int>();
        private readonly List<Face> fitted = new List<Face>();
        private int pass;
        private Vec axis, u, v;

        internal TrimmedCylinderFitter(Mesh mesh, List<Face>[] shells, int[] patch, bool[] covered,
            FeatureGeometry geometry, double tolerance, CancellationToken token)
        {
            this.mesh = mesh;
            this.shells = shells;
            this.patch = patch;
            this.covered = covered;
            this.geometry = geometry;
            this.tolerance = tolerance;
            precision = Math.Min(.0002, .2 * tolerance);
            this.token = token;
            projected = new Vec[mesh.Points.Length];
            eligible = new bool[mesh.Count];
            visited = new int[mesh.Count];
            faceSize = new int[mesh.Count + 1];
            activeBoundary = new bool[mesh.Vertices.Length];
        }

        internal void Fit()
        {
            foreach (var shell in shells)
                foreach (Face face in shell)
                    if (face.Loops != null)
                        foreach (int[] loop in face.Loops)
                            foreach (int slot in loop)
                                if (slot < activeBoundary.Length) activeBoundary[slot] = true;
            for (int t = 0; t < mesh.Count; ++t)
                if (!covered[t]) ++faceSize[patch[t]];
            FitAxis(new Vec(0, 0, 1));
            FitAxis(new Vec(1, 0, 0));
            FitAxis(new Vec(0, 1, 0));
            if (fitted.Count == 0) return;
            foreach (var shell in shells)
                shell.RemoveAll(face => face.Cylinder == null && face.Surface == null && removed.Contains(face.Seed));
            foreach (Face face in fitted) shells[mesh.ShellOf[face.Seed] - 1].Add(face);
        }

        private void FitAxis(Vec direction)
        {
            axis = direction;
            u = axis.Perpendicular();
            v = axis.Cross(u);
            Work.Blocks(projected.Length, 16384, token, (first, last) =>
            {
                for (int i = first; i < last; ++i)
                    projected[i] = mesh.Points[i] - axis * mesh.Points[i].Dot(axis);
            });
            Work.Blocks(eligible.Length, 16384, token, (first, last) =>
            {
                for (int t = first; t < last; ++t)
                    eligible[t] = !covered[t] && mesh.Shells[mesh.ShellOf[t] - 1].Orientable &&
                        Math.Abs(mesh.Normal(t).Dot(axis)) <= .006;
            });
            for (int slot = 0; slot < mesh.Twins.Length; ++slot)
            {
                if ((slot & 16383) == 0) token.ThrowIfCancellationRequested();
                int twin = mesh.Twins[slot];
                if (twin <= slot || !Available(slot / 3) || !Available(twin / 3)) continue;
                int a = mesh.Vertices[slot], b = mesh.Vertices[Mesh.Next(slot)];
                if ((projected[a] - projected[b]).LengthSquared > precision * precision) continue;
                Vec n1 = mesh.Normal(slot / 3), n2 = mesh.Normal(twin / 3);
                double cosine = n1.Dot(n2);
                if (cosine > .99997 || cosine < .94) continue;
                Circle guess;
                if (!SeedCircle(slot, twin, out guess)) continue;
                int sign = Orientation(slot / 3, guess);
                Grow(slot / 3, guess, sign, Math.Min(.004, tolerance * .25));
                if (group.Count < 12 || !FitCircle(out guess)) continue;
                Grow(slot / 3, guess, sign, precision);
                if (group.Count < 12 || !FitCircle(out guess)) continue;
                Accept(slot, guess, sign);
            }
        }

        private bool Available(int t) { return !covered[t] && eligible[t]; }

        private bool SeedCircle(int slot, int twin, out Circle circle)
        {
            Vec a = projected[mesh.Vertices[slot]];
            Vec b = projected[mesh.Vertices[Mesh.Next(Mesh.Next(slot))]] - a;
            Vec c = projected[mesh.Vertices[Mesh.Next(Mesh.Next(twin))]] - a;
            double cross = b.Cross(c).Dot(axis);
            circle = new Circle();
            if (Math.Abs(cross) <= .002 * b.Length * c.Length) return false;
            circle.Center = a + (c.Cross(axis) * b.LengthSquared + axis.Cross(b) * c.LengthSquared) * (.5 / cross);
            circle.Radius = (circle.Center - a).Length;
            return circle.Radius > precision * 4;
        }

        private int Orientation(int t, Circle circle)
        {
            int s = t * 3;
            Vec center = (projected[mesh.Vertices[s]] + projected[mesh.Vertices[s + 1]] +
                projected[mesh.Vertices[s + 2]]) * (1.0 / 3);
            return mesh.Normal(t).Dot(center - circle.Center) > 0 ? 1 : -1;
        }

        private void Grow(int seed, Circle circle, int sign, double error)
        {
            group.Clear();
            ++pass;
            double min = Math.Max(0, circle.Radius - error), max = circle.Radius + error;
            double minSquared = min * min, maxSquared = max * max;
            if (!OnCircle(seed, circle, sign, minSquared, maxSquared)) return;
            group.Add(seed);
            visited[seed] = pass;
            for (int i = 0; i < group.Count; ++i)
            {
                if ((i & 4095) == 0) token.ThrowIfCancellationRequested();
                int from = group[i] * 3;
                for (int slot = from; slot < from + 3; ++slot)
                {
                    int twin = mesh.Twins[slot];
                    if (twin < 0) continue;
                    int t = twin / 3;
                    if (visited[t] == pass || !Available(t)) continue;
                    visited[t] = pass;
                    if (OnCircle(t, circle, sign, minSquared, maxSquared)) group.Add(t);
                }
            }
        }

        private bool OnCircle(int t, Circle circle, int sign, double min, double max)
        {
            int slot = t * 3;
            for (int i = slot; i < slot + 3; ++i)
            {
                double squared = (projected[mesh.Vertices[i]] - circle.Center).LengthSquared;
                if (squared < min || squared > max) return false;
            }
            return Orientation(t, circle) == sign;
        }

        private bool FitCircle(out Circle circle)
        {
            points.Clear();
            foreach (int t in group)
                for (int s = t * 3; s < t * 3 + 3; ++s) points.Add(mesh.Vertices[s]);
            circle = new Circle();
            if (points.Count < 8) return false;
            Vec mean = new Vec();
            foreach (int p in points) mean += projected[p];
            mean *= 1.0 / points.Count;
            double xx = 0, yy = 0, xy = 0, xr = 0, yr = 0;
            foreach (int p in points)
            {
                Vec delta = projected[p] - mean;
                double x = delta.Dot(u), y = delta.Dot(v), r = .5 * (x * x + y * y);
                xx += x * x;
                yy += y * y;
                xy += x * y;
                xr += x * r;
                yr += y * r;
            }
            double det = xx * yy - xy * xy;
            if (det <= 1e-8 * xx * yy) return false;
            circle.Center = mean + u * ((xr * yy - yr * xy) / det) + v * ((yr * xx - xr * xy) / det);
            foreach (int p in points) circle.Radius += (projected[p] - circle.Center).Length;
            circle.Radius /= points.Count;
            return circle.Radius > precision * 4;
        }

        private void Accept(int seedSlot, Circle circle, int sign)
        {
            Vec radial;
            double gap = FindGap(circle, out radial);
            if (gap < 0 || 2 * Math.PI - gap < .2) return;
            var membership = new HashSet<int>(group);
            var counts = new Dictionary<int, int>();
            var boundary = new Dictionary<int, int>();
            double trimError = 0;
            foreach (int t in group)
            {
                int id = patch[t], count;
                counts.TryGetValue(id, out count);
                counts[id] = count + 1;
                int first = t * 3;
                for (int slot = first; slot < first + 3; ++slot)
                {
                    int twin = mesh.Twins[slot];
                    int a = mesh.Start(slot), b = mesh.End(slot);
                    double error = EdgeError(projected[a] - circle.Center, projected[b] - circle.Center, circle.Radius);
                    if (error > tolerance) return;
                    if (twin >= 0 && membership.Contains(twin / 3)) continue;
                    if (twin == -2 || (twin >= 0 && covered[twin / 3] && !activeBoundary[twin]) ||
                        boundary.ContainsKey(a)) return;
                    boundary.Add(a, slot);
                    trimError = Math.Max(trimError, error);
                }
            }
            foreach (var count in counts)
                if (count.Value != faceSize[count.Key]) return;
            var replacements = new List<TrimmedFace>(2);
            int seed = seedSlot / 3;
            if (gap >= .12)
            {
                var loops = BuildLoops(boundary, circle.Center, radial, sign);
                if (loops == null) return;
                replacements.Add(new TrimmedFace { Seed = seed, Loops = loops });
            }
            else
            {
                radial = (projected[mesh.Vertices[seedSlot]] - circle.Center).Unit();
                if (!Split(circle, radial, sign, replacements)) return;
            }
            foreach (int t in group)
            {
                covered[t] = true;
                removed.Add(patch[t] - 1);
            }
            Vec origin = mesh.Points[mesh.Vertices[seed * 3]];
            var surface = new FittedSurface { Kind = SurfaceKind.Cylinder,
                Center = circle.Center + axis * axis.Dot(origin), Axis = axis, Radial = radial,
                Radius = circle.Radius, Outward = sign > 0, Id = geometry.Surfaces.Count };
            geometry.Surfaces.Add(surface);
            geometry.TrimDeviation = Math.Max(geometry.TrimDeviation, trimError);
            foreach (TrimmedFace face in replacements)
            {
                foreach (int[] loop in face.Loops)
                    foreach (int slot in loop) activeBoundary[slot] = true;
                fitted.Add(new Face(face.Seed, face.Loops) { Surface = surface });
            }
        }

        private double FindGap(Circle circle, out Vec radial)
        {
            radial = new Vec();
            var angles = new List<double>(points.Count);
            foreach (int point in points)
            {
                Vec d = projected[point] - circle.Center;
                if (Math.Abs(d.Length - circle.Radius) > precision) return -1;
                angles.Add(Math.Atan2(d.Dot(v), d.Dot(u)));
            }
            angles.Sort();
            double max = 0, middle = 0;
            for (int i = 0; i < angles.Count; ++i)
            {
                double next = i + 1 < angles.Count ? angles[i + 1] : angles[0] + 2 * Math.PI;
                double gap = next - angles[i];
                if (gap <= max) continue;
                max = gap;
                middle = .5 * (next + angles[i]);
            }
            radial = u * Math.Cos(middle) + v * Math.Sin(middle);
            return max;
        }

        private bool Split(Circle circle, Vec start, int sign, List<TrimmedFace> result)
        {
            Vec tangent = axis.Cross(start);
            double cut = Math.PI;
            double closest = double.PositiveInfinity;
            foreach (int point in points)
            {
                double angle = Angle(projected[point] - circle.Center, start, tangent);
                double distance = Math.Abs(angle - Math.PI);
                if (distance >= closest) continue;
                closest = distance;
                cut = angle;
            }
            var halves = new[] { new HashSet<int>(), new HashSet<int>() };
            foreach (int t in group)
            {
                int slot = t * 3;
                Vec centroid = (projected[mesh.Vertices[slot]] + projected[mesh.Vertices[slot + 1]] +
                    projected[mesh.Vertices[slot + 2]]) * (1.0 / 3);
                halves[Angle(centroid - circle.Center, start, tangent) < cut ? 0 : 1].Add(t);
            }
            for (int i = 0; i < halves.Length; ++i)
            {
                if (halves[i].Count == 0) return false;
                var boundary = new Dictionary<int, int>();
                int seed = -1;
                foreach (int t in halves[i])
                {
                    if (seed < 0) seed = t;
                    for (int slot = t * 3; slot < t * 3 + 3; ++slot)
                    {
                        int twin = mesh.Twins[slot];
                        if (twin >= 0 && halves[i].Contains(twin / 3)) continue;
                        int vertex = mesh.Start(slot);
                        if (boundary.ContainsKey(vertex)) return false;
                        boundary.Add(vertex, slot);
                    }
                }
                // Put the parameter seam outside the half while checking its contour orientation.
                double middle = cut * .5 + (i == 0 ? Math.PI : 0);
                Vec reference = start * Math.Cos(middle) + tangent * Math.Sin(middle);
                var loops = BuildLoops(boundary, circle.Center, reference, sign);
                if (loops == null) return false;
                result.Add(new TrimmedFace { Seed = seed, Loops = loops });
            }
            return true;
        }

        private static double EdgeError(Vec a, Vec b, double radius)
        {
            Vec d = b - a;
            double lengthSquared = d.LengthSquared;
            double t = lengthSquared == 0 ? 0 : Math.Max(0, Math.Min(1, -a.Dot(d) / lengthSquared));
            return Math.Max(radius - (a + d * t).Length, Math.Max(a.Length, b.Length) - radius);
        }

        private List<int[]> BuildLoops(Dictionary<int, int> boundary, Vec center, Vec radial, int sign)
        {
            var loops = new List<int[]>();
            var visitedEdges = new HashSet<int>();
            Vec tangent = axis.Cross(radial);
            int outer = -1;
            foreach (int edge in boundary.Values)
            {
                if (visitedEdges.Contains(edge)) continue;
                var loop = new List<int>();
                int slot = edge;
                double area = 0;
                double originHeight = mesh.Points[mesh.Start(slot)].Dot(axis);
                do
                {
                    if (!visitedEdges.Add(slot)) return null;
                    loop.Add(slot);
                    int a = mesh.Start(slot), b = mesh.End(slot);
                    double x = Angle(projected[a] - center, radial, tangent);
                    double y = Angle(projected[b] - center, radial, tangent);
                    if (Math.Abs(x - y) > Math.PI) return null;
                    area += x * (mesh.Points[b].Dot(axis) - originHeight) -
                        y * (mesh.Points[a].Dot(axis) - originHeight);
                    if (!boundary.TryGetValue(b, out slot)) return null;
                }
                while (slot != edge);
                if (loop.Count < 3 || Math.Abs(area) < 1e-12) return null;
                if (area * sign > 0)
                {
                    if (outer != -1) return null;
                    outer = loops.Count;
                }
                loops.Add(loop.ToArray());
            }
            if (outer < 0) return null;
            var outside = loops[outer];
            loops[outer] = loops[0];
            loops[0] = outside;
            return loops;
        }

        private static double Angle(Vec p, Vec radial, Vec tangent)
        {
            double angle = Math.Atan2(p.Dot(tangent), p.Dot(radial));
            return angle < 0 ? angle + 2 * Math.PI : angle;
        }
    }
}
