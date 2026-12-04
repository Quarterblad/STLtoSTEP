using System;
using System.Collections.Generic;
using System.Threading;

namespace StlToStep
{
    internal sealed class Face
    {
        internal readonly int Seed;
        internal readonly List<int[]> Loops;
        internal Cylinder Cylinder;
        internal FittedSurface Surface;
        internal Face(int seed, List<int[]> loops) { Seed = seed; Loops = loops; }
    }

    internal sealed class Cylinder
    {
        internal Vec Base, Top, Axis, Radial;
        internal double Radius;
        internal bool Outward, Periodic;
        internal int FirstPoint, FirstEdge;
    }

    internal sealed class Reconstruction
    {
        private sealed class Ring
        {
            internal Face Face;
            internal int Loop;
            internal Vec Center, Normal;
            internal double Radius;
            internal bool Positive;
            internal bool Used;
        }

        private readonly Mesh mesh;
        private readonly double tolerance;
        private readonly bool continuous;
        private readonly CancellationToken token;
        internal readonly List<Face>[] Faces;
        internal readonly List<Cylinder> Cylinders = new List<Cylinder>();
        internal readonly FeatureGeometry Features;
        internal int CollapsedFaces, CollapsedEdges;
        private readonly int[] patch, wallVisit;
        private readonly bool[] covered;
        private int wallStamp;

        internal Reconstruction(Mesh mesh, double tolerance, bool fit, bool reduce, bool continuous,
            double featureTolerance, CancellationToken token)
        {
            this.mesh = mesh;
            this.tolerance = tolerance;
            this.continuous = continuous;
            this.token = token;
            Faces = new List<Face>[mesh.Shells.Count];
            patch = new int[mesh.Count];
            wallVisit = new int[mesh.Count];
            covered = new bool[mesh.Count];
            Work.Blocks(Faces.Length, 1, token, (first, last) => Faces[first] = Merge(mesh.Shells[first]));
            for (int i = 0; i < Faces.Length; ++i)
                if (mesh.Shells[i].Orientable) RecoverCylinders(Faces[i]);
            Features = new FeatureGeometry(mesh, Cylinders.Count);
            if (fit || continuous)
            {
                new RevolutionFitter(mesh, Faces, patch, covered, Features, featureTolerance, continuous, token).Fit();
            }
            if (fit)
            {
                new CylindricalFilletFitter(mesh, Faces, patch, covered, Features, featureTolerance, token).Fit();
                new TrimmedCylinderFitter(mesh, Faces, patch, covered, Features, featureTolerance, token).Fit();
            }
            if (reduce)
            {
                ReducePlanes();
                CollapsedEdges = EdgeReduction.Apply(mesh, Faces, Features, token);
            }
        }

        private List<Face> Merge(Shell shell)
        {
            var result = new List<Face>();
            var group = new List<int>();
            foreach (int seed in shell.Triangles)
            {
                if ((result.Count & 4095) == 0) token.ThrowIfCancellationRequested();
                if (patch[seed] != 0) continue;
                int id = seed + 1;
                patch[seed] = id;
                if (!shell.Orientable) { result.Add(new Face(seed, null)); continue; }
                Vec origin = mesh.Points[mesh.Vertices[seed * 3]];
                Vec normal = mesh.Normal(seed);
                group.Clear();
                group.Add(seed);
                for (int i = 0; i < group.Count; ++i)
                {
                    if ((i & 16383) == 0) token.ThrowIfCancellationRequested();
                    int slot = group[i] * 3;
                    for (int e = slot; e < slot + 3; ++e)
                    {
                        int twin = mesh.Twins[e];
                        if (twin < 0 || patch[twin / 3] != 0) continue;
                        int t = twin / 3;
                        if (mesh.Normal(t).Dot(normal) < .9999984769132877) continue; // 0.1 degrees
                        int corner = t * 3;
                        if (Math.Abs((mesh.Points[mesh.Vertices[corner]] - origin).Dot(normal)) > tolerance ||
                            Math.Abs((mesh.Points[mesh.Vertices[corner + 1]] - origin).Dot(normal)) > tolerance ||
                            Math.Abs((mesh.Points[mesh.Vertices[corner + 2]] - origin).Dot(normal)) > tolerance) continue;
                        patch[t] = id;
                        group.Add(t);
                    }
                }
                var loops = group.Count > 1 ? Boundary(group, patch, id, normal) : null;
                if (loops != null) result.Add(new Face(seed, loops));
                else
                    foreach (int t in group)
                    {
                        patch[t] = t + 1;
                        result.Add(new Face(t, null));
                    }
            }
            return result;
        }

        private List<int[]> Boundary(List<int> group, int[] membership, int id, Vec normal)
        {
            var outgoing = new Dictionary<int, int>();
            var boundary = new List<int>();
            foreach (int triangle in group)
            {
                for (int slot = triangle * 3; slot < triangle * 3 + 3; ++slot)
                {
                    int twin = mesh.Twins[slot];
                    if (twin >= 0 && membership[twin / 3] == id) continue;
                    int vertex = mesh.Start(slot);
                    if (outgoing.ContainsKey(vertex)) return null;
                    outgoing.Add(vertex, slot);
                    boundary.Add(slot);
                }
            }
            var loops = new List<int[]>();
            int outside = -1;
            foreach (int slot in boundary)
            {
                if (!outgoing.ContainsKey(mesh.Start(slot))) continue;
                var loop = new List<int>();
                int current = slot;
                Vec origin = mesh.Points[mesh.Start(slot)];
                double area = 0;
                do
                {
                    loop.Add(current);
                    Vec a = mesh.Points[mesh.Start(current)] - origin;
                    Vec b = mesh.Points[mesh.End(current)] - origin;
                    area += a.Cross(b).Dot(normal);
                    outgoing.Remove(mesh.Start(current));
                    if (mesh.End(current) == mesh.Start(slot)) break;
                    if (!outgoing.TryGetValue(mesh.End(current), out current)) return null;
                }
                while (true);
                if (loop.Count < 3 || area == 0) return null;
                if (area > 0)
                {
                    if (outside >= 0) return null;
                    outside = loops.Count;
                }
                loops.Add(loop.ToArray());
            }
            if (outside < 0) return null;
            var outer = loops[outside];
            loops[outside] = loops[0];
            loops[0] = outer;
            return loops;
        }

        private void ReducePlanes()
        {
            var available = new Face[mesh.Count + 1];
            for (int i = 0; i < Faces.Length; ++i)
            {
                if (!mesh.Shells[i].Orientable) continue;
                foreach (Face face in Faces[i])
                    if (face.Cylinder == null && face.Surface == null && !HasSyntheticBoundary(face))
                        available[face.Seed + 1] = face;
            }
            var head = new int[available.Length];
            var next = new int[mesh.Count + 1];
            for (int t = 0; t < mesh.Count; ++t)
            {
                int id = patch[t];
                if (covered[t] || available[id] == null) continue;
                next[t + 1] = head[id];
                head[id] = t + 1;
            }
            var membership = new int[mesh.Count];
            var tried = new int[available.Length];
            var consumed = new bool[available.Length];
            var group = new List<int>();
            var triangles = new List<int>();
            for (int i = 0; i < Faces.Length; ++i)
            {
                var result = new List<Face>();
                foreach (Face face in Faces[i])
                {
                    if ((result.Count & 4095) == 0) token.ThrowIfCancellationRequested();
                    int seed = face.Seed + 1;
                    if (available[seed] != face)
                    {
                        if (!consumed[seed]) result.Add(face);
                        continue;
                    }
                    group.Clear();
                    triangles.Clear();
                    tried[seed] = seed;
                    AddPatch(seed, seed, head, next, membership, group, triangles);
                    Vec normal = mesh.Normal(face.Seed), origin = mesh.Points[mesh.Vertices[face.Seed * 3]];
                    for (int j = 0; j < triangles.Count; ++j)
                    {
                        if ((j & 16383) == 0) token.ThrowIfCancellationRequested();
                        for (int side = 0; side < 3; ++side)
                        {
                            int twin = mesh.Twins[triangles[j] * 3 + side];
                            if (twin < 0 || covered[twin / 3]) continue;
                            int neighbor = patch[twin / 3];
                            if (available[neighbor] == null || tried[neighbor] == seed) continue;
                            tried[neighbor] = seed;
                            if (NearPlane(head[neighbor], next, normal, origin))
                                AddPatch(neighbor, seed, head, next, membership, group, triangles);
                        }
                    }
                    var loops = group.Count > 1 ? Boundary(triangles, membership, seed, normal) : null;
                    if (loops == null)
                    {
                        foreach (int id in group) result.Add(available[id]);
                    }
                    else
                    {
                        CollapsedFaces += group.Count - 1;
                        result.Add(new Face(face.Seed, loops));
                    }
                    foreach (int id in group)
                    {
                        available[id] = null;
                        consumed[id] = true;
                    }
                }
                Faces[i] = result;
            }
        }

        private bool HasSyntheticBoundary(Face face)
        {
            if (face.Loops == null) return false;
            foreach (int[] loop in face.Loops)
                foreach (int slot in loop)
                    if (slot >= mesh.Vertices.Length) return true;
            return false;
        }

        private static void AddPatch(int id, int seed, int[] head, int[] next,
            int[] membership, List<int> group, List<int> triangles)
        {
            group.Add(id);
            for (int t = head[id]; t != 0; t = next[t])
            {
                membership[t - 1] = seed;
                triangles.Add(t - 1);
            }
        }

        private bool NearPlane(int first, int[] next, Vec normal, Vec origin)
        {
            for (int t = first; t != 0; t = next[t])
            {
                int triangle = t - 1;
                if (mesh.Normal(triangle).Dot(normal) < .9961946980917455) return false; // 5 degrees
                int start = triangle * 3;
                for (int i = start; i < start + 3; ++i)
                    if (Math.Abs((mesh.Points[mesh.Vertices[i]] - origin).Dot(normal)) > tolerance * .5)
                        return false;
            }
            return true;
        }

        private void RecoverCylinders(List<Face> faces)
        {
            var ringBySlot = new Dictionary<int, Ring>();
            var rings = new List<Ring>();
            var removed = new HashSet<int>();
            foreach (Face face in faces)
            {
                if (face.Loops == null) continue;
                for (int i = 0; i < face.Loops.Count; ++i)
                {
                    Ring ring = FitRing(face, i);
                    if (ring == null) continue;
                    rings.Add(ring);
                    foreach (int slot in face.Loops[i]) ringBySlot.Add(slot, ring);
                }
            }
            var cylinders = new List<Face>();
            var strip = new List<int>();
            foreach (Ring ring in rings)
            {
                token.ThrowIfCancellationRequested();
                if (ring.Used) continue;
                Ring paired;
                Cylinder cylinder = FitCylinder(ring, ringBySlot, strip, removed, out paired);
                if (cylinder == null) continue;
                int points = checked(mesh.Points.Length + Cylinders.Count * 4);
                int edge = checked(Cylinders.Count * 6);
                cylinder.FirstPoint = points;
                cylinder.FirstEdge = edge;
                Cylinders.Add(cylinder);
                foreach (int triangle in strip)
                {
                    removed.Add(triangle);
                    covered[triangle] = true;
                }
                ring.Used = paired.Used = true;
                ReplaceRing(ring, edge, cylinder.Axis);
                ReplaceRing(paired, edge + 2, cylinder.Axis);
                cylinder.Periodic = continuous;
                if (continuous)
                    cylinders.Add(new Face(strip[0], new List<int[]> { PeriodicWallLoop(edge, cylinder.Outward) }) { Cylinder = cylinder });
                else
                {
                    cylinders.Add(new Face(strip[0], new List<int[]> { WallLoop(edge, 0, cylinder.Outward) }) { Cylinder = cylinder });
                    cylinders.Add(new Face(strip[0], new List<int[]> { WallLoop(edge, 1, cylinder.Outward) }) { Cylinder = cylinder });
                }
            }
            if (removed.Count == 0) return;
            faces.RemoveAll(face => removed.Contains(face.Seed));
            faces.AddRange(cylinders);
        }

        private Ring FitRing(Face face, int loopIndex)
        {
            int[] loop = face.Loops[loopIndex];
            if (loop.Length < 12) return null;
            Vec n = mesh.Normal(face.Seed), u = n.Perpendicular(), v = n.Cross(u);
            Vec anchor = mesh.Points[mesh.Start(loop[0])];
            Vec mean = new Vec();
            foreach (int slot in loop)
            {
                if (mesh.Twins[slot] < 0) return null;
                mean += mesh.Points[mesh.Start(slot)] - anchor;
            }
            mean = anchor + mean * (1.0 / loop.Length);
            double xx = 0, yy = 0, xy = 0, xr = 0, yr = 0;
            foreach (int slot in loop)
            {
                Vec p = mesh.Points[mesh.Start(slot)] - mean;
                double x = p.Dot(u), y = p.Dot(v), r = (x * x + y * y) * .5;
                if (Math.Abs(p.Dot(n)) > tolerance) return null;
                xx += x * x; yy += y * y; xy += x * y;
                xr += x * r; yr += y * r;
            }
            double det = xx * yy - xy * xy;
            if (det <= 1e-12 * xx * yy) return null;
            Vec center = mean + u * ((xr * yy - yr * xy) / det) + v * ((yr * xx - xr * xy) / det);
            Vec first = mesh.Points[mesh.Start(loop[0])] - center;
            double radius = (first - n * first.Dot(n)).Length;
            if (radius <= 4 * tolerance) return null;
            double error = Math.Min(tolerance * .5, radius * .001);
            double sign = loopIndex == 0 ? 1 : -1;
            double angle = 0;
            foreach (int slot in loop)
            {
                Vec a = mesh.Points[mesh.Start(slot)] - center;
                Vec b = mesh.Points[mesh.End(slot)] - center;
                a -= n * a.Dot(n);
                b -= n * b.Dot(n);
                if (Math.Abs(a.Length - radius) > error) return null;
                double turn = Math.Atan2(sign * n.Dot(a.Cross(b)), a.Dot(b));
                if (turn <= 1e-8 || turn >= Math.PI * .5) return null;
                angle += turn;
            }
            if (Math.Abs(angle - Math.PI * 2) > 1e-6) return null;
            return new Ring { Face = face, Loop = loopIndex, Center = center, Normal = n, Radius = radius, Positive = loopIndex == 0 };
        }

        private Cylinder FitCylinder(Ring ring, Dictionary<int, Ring> rings, List<int> strip,
            HashSet<int> removed, out Ring paired)
        {
            paired = null;
            int[] startLoop = ring.Face.Loops[ring.Loop];
            int seed = mesh.Twins[startLoop[0]] / 3;
            Vec axis = ring.Normal;
            double radialError = Math.Min(tolerance, ring.Radius * .002);
            int radialSign = WallSense(seed, ring, radialError);
            if (radialSign == 0 || removed.Contains(seed)) return null;
            int stamp = ++wallStamp;
            strip.Clear();
            strip.Add(seed);
            wallVisit[seed] = stamp;
            int firstEdges = 0, secondEdges = 0;
            for (int i = 0; i < strip.Count; ++i)
            {
                if ((i & 4095) == 0) token.ThrowIfCancellationRequested();
                int triangle = strip[i];
                for (int slot = triangle * 3; slot < triangle * 3 + 3; ++slot)
                {
                    int twin = mesh.Twins[slot];
                    if (twin < 0) return null;
                    Ring boundary;
                    if (rings.TryGetValue(twin, out boundary))
                    {
                        if (boundary == ring) ++firstEdges;
                        else
                        {
                            if (boundary.Used || (paired != null && paired != boundary)) return null;
                            paired = boundary;
                            ++secondEdges;
                        }
                        continue;
                    }
                    int neighbor = twin / 3;
                    if (wallVisit[neighbor] == stamp) continue;
                    if (removed.Contains(neighbor) || WallSense(neighbor, ring, radialError) != radialSign) return null;
                    wallVisit[neighbor] = stamp;
                    strip.Add(neighbor);
                }
            }
            if (paired == null || firstEdges != startLoop.Length || secondEdges != paired.Face.Loops[paired.Loop].Length ||
                Math.Abs(paired.Normal.Dot(axis)) < .9999999999 || Math.Abs(ring.Radius - paired.Radius) > radialError)
                return null;
            Vec displacement = paired.Center - ring.Center;
            double height = displacement.Dot(axis);
            if (Math.Abs(height) <= tolerance * 4 || (displacement - axis * height).Length > radialError) return null;
            if (height < 0) { axis *= -1; height = -height; }
            Vec top = ring.Center + axis * height;
            foreach (int slot in paired.Face.Loops[paired.Loop])
            {
                Vec delta = mesh.Points[mesh.Start(slot)] - top;
                double z = delta.Dot(axis);
                if (Math.Abs(z) > tolerance || Math.Abs((delta - axis * z).Length - ring.Radius) > tolerance) return null;
            }
            foreach (int t in strip)
            {
                for (int corner = t * 3; corner < t * 3 + 3; ++corner)
                {
                    double z = (mesh.Points[mesh.Vertices[corner]] - ring.Center).Dot(axis);
                    if (z < -tolerance || z > height + tolerance) return null;
                }
            }
            bool outward = radialSign > 0;
            if (WindsForward(ring, axis) == outward || WindsForward(paired, axis) != outward) return null;
            return new Cylinder { Axis = axis, Base = ring.Center, Top = top, Radial = axis.Perpendicular(),
                Radius = ring.Radius, Outward = outward };
        }

        private int WallSense(int triangle, Ring ring, double error)
        {
            Vec normal = mesh.Normal(triangle);
            if (Math.Abs(normal.Dot(ring.Normal)) > .005) return 0;
            Vec sum = new Vec();
            for (int corner = triangle * 3; corner < triangle * 3 + 3; ++corner)
            {
                Vec d = mesh.Points[mesh.Vertices[corner]] - ring.Center;
                Vec radial = d - ring.Normal * d.Dot(ring.Normal);
                if (Math.Abs(radial.Length - ring.Radius) > error) return 0;
                sum += radial;
            }
            double alignment = sum.Unit().Dot(normal);
            return Math.Abs(alignment) < .75 ? 0 : (alignment > 0 ? 1 : -1);
        }

        private static bool WindsForward(Ring ring, Vec axis) { return ring.Positive == (ring.Normal.Dot(axis) > 0); }

        private void ReplaceRing(Ring ring, int edge, Vec axis)
        {
            bool forward = WindsForward(ring, axis);
            ring.Face.Loops[ring.Loop] = new[] { Use(edge, forward), Use(edge + 1, forward) };
        }

        private int[] WallLoop(int edge, int side, bool forward)
        {
            var loop = new[] { Use(edge + side, true), Use(edge + 4 + (1 - side), true),
                Use(edge + 2 + side, false), Use(edge + 4 + side, false) };
            if (!forward)
            {
                Array.Reverse(loop);
                for (int i = 0; i < loop.Length; ++i)
                    loop[i] = mesh.Vertices.Length + ((loop[i] - mesh.Vertices.Length) ^ 1);
            }
            return loop;
        }

        private int[] PeriodicWallLoop(int edge, bool forward)
        {
            var loop = new[] { Use(edge, true), Use(edge + 1, true), Use(edge + 4, true),
                Use(edge + 3, false), Use(edge + 2, false), Use(edge + 4, false) };
            if (!forward)
            {
                Array.Reverse(loop);
                for (int i = 0; i < loop.Length; ++i)
                    loop[i] = mesh.Vertices.Length + ((loop[i] - mesh.Vertices.Length) ^ 1);
            }
            return loop;
        }

        private int Use(int edge, bool forward) { return checked(mesh.Vertices.Length + 2 * edge + (forward ? 0 : 1)); }
    }
}
