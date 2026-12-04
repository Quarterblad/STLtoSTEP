using System;
using System.Collections.Generic;
using System.IO;
using System.Threading;

namespace StlToStep
{
    internal sealed class Shell
    {
        internal readonly List<int> Triangles = new List<int>();
        internal bool Closed = true;
        internal bool Orientable = true;
        internal int Parent = -1;
        internal int Depth;
        internal Vec Min, Max;
        internal double Volume;
    }

    internal sealed class Mesh
    {
        internal Vec[] Points;
        internal Vec[] Normals;
        internal int[] Vertices, Twins, ShellOf;
        internal bool[] Flipped;
        internal readonly List<Shell> Shells = new List<Shell>();
        internal int Discarded, NonManifoldEdges, StitchedEdges;
        internal int Count { get { return Normals.Length; } }

        internal static Mesh Build(Vec[] raw, CancellationToken token)
        {
            var mesh = new Mesh();
            mesh.Weld(raw, raw.Length, token);
            return mesh;
        }

        internal void SetNormals(Vec[] normals, CancellationToken token)
        {
            int count = 0;
            for (int i = 0; i < normals.Length; ++i)
            {
                if ((i & 65535) == 0) token.ThrowIfCancellationRequested();
                if (normals[i].LengthSquared == 0) continue;
                if (i != count)
                {
                    normals[count] = normals[i];
                    Array.Copy(Vertices, i * 3, Vertices, count * 3, 3);
                }
                ++count;
            }
            if (count == 0) throw new InvalidDataException("В STL нет треугольников ненулевой площади.");
            Discarded = normals.Length - count;
            if (Discarded != 0)
            {
                Array.Resize(ref normals, count);
                Array.Resize(ref Vertices, count * 3);
            }
            Normals = normals;
        }

        private void Weld(Vec[] raw, int count, CancellationToken token)
        {
            if (count < 32768 || Work.Workers == 1)
            {
                var ids = new Dictionary<Vec, int>();
                var points = new List<Vec>();
                Vertices = new int[count];
                for (int i = 0; i < count; ++i)
                    Vertices[i] = GetVertex(raw[i], ids, points);
                Points = points.ToArray();
                return;
            }

            const int shards = 64;
            var partitions = Work.Partition(count, shards, token, i => raw[i].GetHashCode());
            var pointsByShard = new List<Vec>[shards];
            Vertices = new int[count];
            Work.Blocks(shards, 1, token, (s, end) =>
            {
                var ids = new Dictionary<Vec, int>();
                var points = new List<Vec>();
                foreach (var block in partitions)
                    foreach (int i in block[s])
                        Vertices[i] = GetVertex(raw[i], ids, points);
                pointsByShard[s] = points;
            });
            var offsets = new int[shards + 1];
            for (int s = 0; s < shards; ++s) offsets[s + 1] = offsets[s] + pointsByShard[s].Count;
            Points = new Vec[offsets[shards]];
            Work.Blocks(shards, 1, token, (s, end) =>
            {
                pointsByShard[s].CopyTo(Points, offsets[s]);
                foreach (var block in partitions)
                    foreach (int i in block[s]) Vertices[i] += offsets[s];
            });
        }

        private static int GetVertex(Vec point, Dictionary<Vec, int> ids, List<Vec> points)
        {
            int index;
            if (ids.TryGetValue(point, out index)) return index;
            index = points.Count;
            ids.Add(point, index);
            points.Add(point);
            return index;
        }

        internal void Connect(CancellationToken token)
        {
            LinkEdges(token);
            if (NonManifoldEdges == 0)
            {
                var repairs = CollinearSeams.Find(this, token);
                if (repairs.Count != 0)
                {
                    int[] originalVertices = Vertices, originalTwins = Twins;
                    Vec[] originalNormals = Normals;
                    StitchedEdges = repairs.Count;
                    CollinearSeams.Split(this, repairs, token);
                    LinkEdges(token);
                    if (NonManifoldEdges != 0)
                    {
                        Vertices = originalVertices;
                        Normals = originalNormals;
                        Twins = originalTwins;
                        NonManifoldEdges = StitchedEdges = 0;
                    }
                }
            }
            Orient(token);
        }

        private void LinkEdges(CancellationToken token)
        {
            Twins = new int[Vertices.Length];
            if (Vertices.Length < 32768 || Work.Workers == 1)
            {
                var edges = new Dictionary<long, int>();
                for (int i = 0; i < Vertices.Length; ++i) NonManifoldEdges += AddEdge(i, edges);
            }
            else
            {
                const int shards = 64;
                var blocks = Work.Partition(Vertices.Length, shards, token, i =>
                {
                    long key = EdgeKey(i);
                    return (int)Work.Mix((uint)key ^ Work.Mix((uint)(key >> 32)));
                });
                Work.Blocks(shards, 1, token, (s, end) =>
                {
                    var edges = new Dictionary<long, int>();
                    int count = 0;
                    foreach (var block in blocks)
                        foreach (int i in block[s]) count += AddEdge(i, edges);
                    Interlocked.Add(ref NonManifoldEdges, count);
                });
            }
        }

        private long EdgeKey(int slot)
        {
            int a = Vertices[slot], b = Vertices[Next(slot)];
            return ((long)Math.Min(a, b) << 32) | (uint)Math.Max(a, b);
        }

        private int AddEdge(int slot, Dictionary<long, int> edges)
        {
            long key = EdgeKey(slot);
            int other;
            if (!edges.TryGetValue(key, out other))
            {
                edges.Add(key, slot);
                Twins[slot] = -1;
                return 0;
            }
            int second = Twins[other];
            if (second == -1)
            {
                Twins[slot] = other;
                Twins[other] = slot;
                return 0;
            }
            if (second >= 0) Twins[second] = -2;
            Twins[other] = Twins[slot] = -2;
            return second >= 0 ? 1 : 0;
        }

        private void Orient(CancellationToken token)
        {
            ShellOf = new int[Count]; // Shell index + 1, zero means unvisited.
            Flipped = new bool[Count];
            for (int seed = 0; seed < Count; ++seed)
            {
                if ((seed & 16383) == 0) token.ThrowIfCancellationRequested();
                if (ShellOf[seed] != 0) continue;
                var shell = new Shell();
                Shells.Add(shell);
                int shellId = Shells.Count;
                shell.Triangles.Add(seed);
                ShellOf[seed] = shellId;
                for (int i = 0; i < shell.Triangles.Count; ++i)
                {
                    if ((i & 16383) == 0) token.ThrowIfCancellationRequested();
                    int triangle = shell.Triangles[i];
                    for (int slot = triangle * 3; slot < triangle * 3 + 3; ++slot)
                    {
                        int twin = Twins[slot];
                        if (twin < 0)
                        {
                            shell.Closed = false;
                            continue;
                        }
                        int neighbor = twin / 3;
                        bool flip = Flipped[triangle] ^ (Vertices[slot] == Vertices[twin]);
                        if (ShellOf[neighbor] == 0)
                        {
                            Flipped[neighbor] = flip;
                            ShellOf[neighbor] = shellId;
                            shell.Triangles.Add(neighbor);
                        }
                        else if (Flipped[neighbor] != flip)
                            shell.Orientable = shell.Closed = false;
                    }
                }
                if (shell.Closed) Measure(shell, token);
            }
            NestShells(token);
        }

        private void Measure(Shell shell, CancellationToken token)
        {
            Vec origin = Points[Vertices[shell.Triangles[0] * 3]];
            Vec min = origin, max = origin;
            double volume = 0, error = 0;
            for (int i = 0; i < shell.Triangles.Count; ++i)
            {
                if ((i & 16383) == 0) token.ThrowIfCancellationRequested();
                int t = shell.Triangles[i];
                int slot = t * 3;
                Vec a = Points[Vertices[slot]], b = Points[Vertices[slot + 1]], c = Points[Vertices[slot + 2]];
                min = Min(min, Min(a, Min(b, c)));
                max = Max(max, Max(a, Max(b, c)));
                double signed = (a - origin).Dot((b - origin).Cross(c - origin));
                double increment = (Flipped[t] ? -signed : signed) - error;
                double sum = volume + increment;
                error = (sum - volume) - increment;
                volume = sum;
            }
            if (volume == 0)
            {
                shell.Orientable = shell.Closed = false;
                return;
            }
            if (volume < 0)
                foreach (int triangle in shell.Triangles) Flipped[triangle] = !Flipped[triangle];
            shell.Min = min;
            shell.Max = max;
            shell.Volume = Math.Abs(volume);
        }

        private void NestShells(CancellationToken token)
        {
            var closed = new List<int>();
            for (int i = 0; i < Shells.Count; ++i)
                if (Shells[i].Closed) closed.Add(i);
            closed.Sort((a, b) => Shells[b].Volume.CompareTo(Shells[a].Volume));
            int equalStart = 0;
            for (int i = 1; i < closed.Count; ++i)
            {
                token.ThrowIfCancellationRequested();
                var shell = Shells[closed[i]];
                if (shell.Volume < Shells[closed[i - 1]].Volume) equalStart = i;
                Vec point = Points[Vertices[shell.Triangles[0] * 3]];
                for (int j = equalStart - 1; j >= 0; --j)
                {
                    var other = Shells[closed[j]];
                    if (!Encloses(other, shell)) continue;
                    if (!Contains(other, point, token)) continue;
                    shell.Parent = closed[j];
                    shell.Depth = other.Depth + 1;
                    break;
                }
                // Void shells are stored STEP-outward; ORIENTED_CLOSED_SHELL inverts them.
            }
        }

        private bool Contains(Shell shell, Vec point, CancellationToken token)
        {
            var directions = new[] { new Vec(1, .27163, .63457), new Vec(.74631, 1, -.38423), new Vec(-.21671, .36977, 1) };
            foreach (Vec direction in directions)
            {
                int hits = 0;
                bool ambiguous = false;
                for (int i = 0; i < shell.Triangles.Count; ++i)
                {
                    if ((i & 16383) == 0) token.ThrowIfCancellationRequested();
                    int slot = shell.Triangles[i] * 3;
                    Vec a = Points[Vertices[slot]];
                    Vec u = Points[Vertices[slot + 1]] - a, v = Points[Vertices[slot + 2]] - a;
                    Vec q = direction.Cross(v), t = point - a;
                    double det = u.Dot(q);
                    if (Math.Abs(det) <= 1e-13 * u.Length * v.Length) continue;
                    double x = t.Dot(q) / det;
                    if (x < -1e-10 || x > 1.0000000001) continue;
                    Vec cross = t.Cross(u);
                    double y = direction.Dot(cross) / det;
                    if (y < -1e-10 || x + y > 1.0000000001 || v.Dot(cross) / det <= 0) continue;
                    if (x < 1e-10 || y < 1e-10 || x + y > .9999999999) { ambiguous = true; break; }
                    ++hits;
                }
                if (!ambiguous) return (hits & 1) != 0;
            }
            return false;
        }

        private static bool Encloses(Shell outer, Shell inner)
        {
            return outer.Min.X < inner.Min.X && outer.Min.Y < inner.Min.Y && outer.Min.Z < inner.Min.Z &&
                outer.Max.X > inner.Max.X && outer.Max.Y > inner.Max.Y && outer.Max.Z > inner.Max.Z;
        }

        private static Vec Min(Vec a, Vec b) { return new Vec(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z)); }
        private static Vec Max(Vec a, Vec b) { return new Vec(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z)); }
        internal static int Next(int slot) { return slot % 3 == 2 ? slot - 2 : slot + 1; }
        internal int Start(int slot) { return Vertices[Flipped[slot / 3] ? Next(slot) : slot]; }
        internal int End(int slot) { return Vertices[Flipped[slot / 3] ? slot : Next(slot)]; }
        internal int FaceSlot(int triangle, int side) { return triangle * 3 + (Flipped[triangle] ? 2 - side : side); }
        internal Vec Normal(int triangle) { return Flipped[triangle] ? Normals[triangle] * -1 : Normals[triangle]; }
    }
}
