using System;
using System.Collections.Generic;
using System.Threading;

namespace StlToStep
{
    internal sealed class CylindricalFilletFitter
    {
        private struct Trim
        {
            internal int Edge, Count;
        }

        private sealed class Arc
        {
            internal Vec Center, Axis, Start;
            internal double Radius, Sweep;
            internal int Sign, Count;
        }

        private readonly Mesh mesh;
        private readonly List<Face>[] shells;
        private readonly int[] patch, faceSize, next, seen;
        private readonly bool[] covered, replaced;
        private readonly FeatureGeometry geometry;
        private readonly CancellationToken token;
        private readonly double tolerance, precision;
        private readonly Dictionary<int, Trim> trims = new Dictionary<int, Trim>();
        private readonly List<int> wall = new List<int>();
        private readonly Dictionary<int, int> boundary = new Dictionary<int, int>();
        private readonly Dictionary<int, int> faceCoverage = new Dictionary<int, int>();
        private readonly HashSet<int> removed = new HashSet<int>();
        private readonly List<Face> fitted = new List<Face>();
        private int pass;

        internal CylindricalFilletFitter(Mesh mesh, List<Face>[] shells, int[] patch, bool[] covered,
            FeatureGeometry geometry, double tolerance, CancellationToken token)
        {
            this.mesh = mesh;
            this.shells = shells;
            this.patch = patch;
            this.covered = covered;
            this.geometry = geometry;
            this.token = token;
            this.tolerance = tolerance;
            precision = Math.Min(.0002, .2 * tolerance);
            faceSize = new int[mesh.Count + 1];
            seen = new int[mesh.Count];
            next = new int[mesh.Vertices.Length];
            replaced = new bool[next.Length];
        }

        internal void Fit()
        {
            foreach (var shell in shells)
                foreach (Face face in shell)
                    if (Planar(face))
                        foreach (int[] loop in face.Loops)
                            for (int i = 0; i < loop.Length; ++i)
                            {
                                int slot = loop[i];
                                if (slot < next.Length) next[slot] = loop[(i + 1) % loop.Length] + 1;
                            }
            for (int t = 0; t < mesh.Count; ++t)
                if (!covered[t]) ++faceSize[patch[t]];
            foreach (var shell in shells)
                foreach (Face face in shell)
                {
                    if (!Planar(face) || covered[face.Seed]) continue;
                    token.ThrowIfCancellationRequested();
                    foreach (int[] loop in face.Loops)
                    {
                        if (loop.Length < 6) continue;
                        for (int i = 0; i < loop.Length; ++i)
                        {
                            Arc arc = FitArc(loop, i, mesh.Normal(face.Seed));
                            if (arc != null && FitWall(loop, i, arc)) i += arc.Count - 1;
                        }
                    }
                }
            if (fitted.Count == 0) return;
            foreach (var shell in shells)
            {
                shell.RemoveAll(face => face.Cylinder == null && face.Surface == null && removed.Contains(face.Seed));
                foreach (Face face in shell)
                    if (Planar(face))
                        for (int i = 0; i < face.Loops.Count; ++i)
                            face.Loops[i] = TrimLoop(face.Loops[i]);
            }
            foreach (Face face in fitted) shells[mesh.ShellOf[face.Seed] - 1].Add(face);
        }

        private static bool Planar(Face face)
        {
            return face.Loops != null && face.Cylinder == null && face.Surface == null;
        }

        private bool Available(int slot)
        {
            return slot < next.Length && mesh.Twins[slot] >= 0 && !replaced[slot] &&
                !covered[slot / 3] && !covered[mesh.Twins[slot] / 3];
        }

        private Arc FitArc(int[] loop, int start, Vec axis)
        {
            for (int i = 0; i < 4; ++i)
                if (!Available(loop[(start + i) % loop.Length])) return null;
            Vec a = mesh.Points[mesh.Start(loop[start])];
            Vec b = mesh.Points[mesh.Start(loop[(start + 2) % loop.Length])] - a;
            Vec c = mesh.Points[mesh.End(loop[(start + 3) % loop.Length])] - a;
            double area = b.Cross(c).Dot(axis);
            if (Math.Abs(area) < .02 * b.Length * c.Length) return null;
            Vec center = a + (c.Cross(axis) * b.LengthSquared + axis.Cross(b) * c.LengthSquared) * (.5 / area);
            Vec radial = a - center;
            double radius = radial.Length;
            if (radius < precision * 4) return null;
            var arc = new Arc { Center = center, Axis = axis, Start = radial.Unit(), Radius = radius, Sign = Math.Sign(area) };
            double sweep = 0;
            for (int i = 0; i < loop.Length - 1; ++i)
            {
                int slot = loop[(start + i) % loop.Length];
                if (!Available(slot)) break;
                Vec from = mesh.Points[mesh.Start(slot)] - center, to = mesh.Points[mesh.End(slot)] - center;
                double turn = arc.Sign * Math.Atan2(from.Cross(to).Dot(axis), from.Dot(to));
                if (turn < .003 || turn > .8 || sweep + turn >= Math.PI - .01 ||
                    Math.Abs(to.Length - radius) > precision || radius * (1 - Math.Cos(turn * .5)) > tolerance)
                    break;
                sweep += turn;
                ++arc.Count;
            }
            arc.Sweep = sweep;
            return arc.Count >= 4 && sweep >= .18 ? arc : null;
        }

        private bool FitWall(int[] loop, int start, Arc arc)
        {
            int seed = mesh.Twins[loop[start]] / 3;
            double height = 0;
            for (int slot = seed * 3; slot < seed * 3 + 3; ++slot)
            {
                double z = (mesh.Points[mesh.Vertices[slot]] - arc.Center).Dot(arc.Axis);
                if (Math.Abs(z) > Math.Abs(height)) height = z;
            }
            if (Math.Abs(height) < precision * 8) return false;
            int sign = WallSense(seed, arc, height);
            if (sign == 0) return false;
            ++pass;
            wall.Clear();
            wall.Add(seed);
            seen[seed] = pass;
            boundary.Clear();
            faceCoverage.Clear();
            for (int i = 0; i < wall.Count; ++i)
            {
                if ((i & 4095) == 0) token.ThrowIfCancellationRequested();
                int triangle = wall[i];
                int key = patch[triangle], count;
                faceCoverage.TryGetValue(key, out count);
                faceCoverage[key] = count + 1;
                for (int slot = triangle * 3; slot < triangle * 3 + 3; ++slot)
                {
                    int twin = mesh.Twins[slot];
                    if (twin < 0 || covered[twin / 3]) return false;
                    int neighbor = twin / 3;
                    if (seen[neighbor] == pass) continue;
                    if (WallSense(neighbor, arc, height) == sign)
                    {
                        seen[neighbor] = pass;
                        wall.Add(neighbor);
                    }
                    else
                    {
                        int vertex = mesh.Start(slot);
                        if (boundary.ContainsKey(vertex)) return false;
                        boundary.Add(vertex, slot);
                    }
                }
            }
            foreach (var entry in faceCoverage)
                if (entry.Value != faceSize[entry.Key]) return false;

            int lastCap = loop[(start + arc.Count - 1) % loop.Length];
            int initial = mesh.Twins[lastCap], slotAt = initial;
            for (int i = arc.Count - 1; i >= 0; --i)
            {
                if (slotAt != mesh.Twins[loop[(start + i) % loop.Length]] ||
                    !boundary.TryGetValue(mesh.End(slotAt), out slotAt)) return false;
            }
            int seamA = slotAt;
            if (!Across(seamA, arc) || !boundary.TryGetValue(mesh.End(seamA), out slotAt)) return false;
            var other = new List<int>();
            while (!Across(slotAt, arc))
            {
                int cap = mesh.Twins[slotAt];
                if (next[cap] == 0 || !Available(cap) || other.Count >= boundary.Count ||
                    Math.Abs(mesh.Normal(cap / 3).Dot(arc.Axis)) < 1 - 1e-8) return false;
                other.Add(cap);
                if (!boundary.TryGetValue(mesh.End(slotAt), out slotAt)) return false;
            }
            int seamB = slotAt;
            if (other.Count < 4 || other.Count + arc.Count + 2 != boundary.Count ||
                mesh.End(seamB) != mesh.Start(initial)) return false;
            other.Reverse();
            for (int i = 1; i < other.Count; ++i)
                if (next[other[i - 1]] != other[i] + 1) return false;

            var current = new int[arc.Count];
            for (int i = 0; i < current.Length; ++i) current[i] = loop[(start + i) % loop.Length];
            Vec otherCenter = arc.Center + arc.Axis * height;
            int trimA = AddTrim(current, arc.Center, arc.Axis, arc.Radius);
            int trimB = AddTrim(other, otherCenter, arc.Axis, arc.Radius);
            var surface = new FittedSurface { Kind = SurfaceKind.Cylinder, Center = arc.Center, Axis = arc.Axis,
                Radial = arc.Start, Radius = arc.Radius, Outward = sign > 0, Id = geometry.Surfaces.Count };
            geometry.Surfaces.Add(surface);
            fitted.Add(new Face(seed, new List<int[]> { new[]
                { geometry.Use(trimA, false), seamA, geometry.Use(trimB, false), seamB } }) { Surface = surface });
            foreach (int t in wall)
            {
                covered[t] = true;
                removed.Add(patch[t] - 1);
            }
            return true;
        }

        private int WallSense(int triangle, Arc arc, double height)
        {
            Vec normal = mesh.Normal(triangle);
            if (Math.Abs(normal.Dot(arc.Axis)) > .005) return 0;
            Vec first = new Vec(), previous = new Vec(), sum = new Vec();
            int slot = triangle * 3, high = 0;
            for (int i = slot; i < slot + 3; ++i)
            {
                Vec offset = mesh.Points[mesh.Vertices[i]] - arc.Center;
                double z = offset.Dot(arc.Axis);
                if (Math.Abs(z - height) <= precision) ++high;
                else if (Math.Abs(z) > precision) return 0;
                Vec radial = offset - arc.Axis * z;
                double length = radial.Length;
                if (Math.Abs(length - arc.Radius) > precision) return 0;
                double angle = arc.Sign * Math.Atan2(arc.Start.Cross(radial).Dot(arc.Axis), arc.Start.Dot(radial));
                double angularError = 2 * precision / arc.Radius;
                if (angle < -angularError || angle > arc.Sweep + angularError) return 0;
                if (i == slot) first = radial;
                else if (Math.Abs((previous + radial).Length * .5 - arc.Radius) > tolerance) return 0;
                previous = radial;
                sum += radial;
            }
            if (high == 0 || high == 3 || Math.Abs(sum.Length / 3 - arc.Radius) > tolerance ||
                Math.Abs((previous + first).Length * .5 - arc.Radius) > tolerance) return 0;
            double sense = sum.Unit().Dot(normal);
            return Math.Abs(sense) < .7 ? 0 : Math.Sign(sense);
        }

        private bool Across(int slot, Arc arc)
        {
            Vec delta = mesh.Points[mesh.End(slot)] - mesh.Points[mesh.Start(slot)];
            return (delta - arc.Axis * delta.Dot(arc.Axis)).Length <= precision;
        }

        private int AddTrim(IList<int> path, Vec center, Vec axis, double radius)
        {
            int first = path[0], a = mesh.Start(first), b = mesh.End(path[path.Count - 1]);
            Vec start = mesh.Points[a] - center, end = mesh.Points[b] - center;
            if (start.Cross(end).Dot(axis) < 0) axis *= -1;
            int edge = geometry.AddEdge(a, b, new FittedArc { Center = center, Axis = axis,
                Radial = (start - axis * start.Dot(axis)).Unit(), Radius = radius });
            trims.Add(first, new Trim { Edge = edge, Count = path.Count });
            foreach (int slot in path) replaced[slot] = true;
            return edge;
        }

        private int[] TrimLoop(int[] loop)
        {
            int start = -1;
            for (int i = 0; i < loop.Length; ++i)
            {
                int slot = loop[i];
                if (slot >= replaced.Length || !replaced[slot]) continue;
                if (trims.ContainsKey(slot)) { start = i; break; }
            }
            if (start < 0) return loop;
            var result = new List<int>();
            for (int i = 0; i < loop.Length;)
            {
                int slot = loop[(start + i) % loop.Length];
                Trim trim;
                if (trims.TryGetValue(slot, out trim))
                {
                    result.Add(geometry.Use(trim.Edge, true));
                    i += trim.Count;
                }
                else { result.Add(slot); ++i; }
            }
            return result.ToArray();
        }
    }
}
